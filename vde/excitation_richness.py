"""Research-only bicycle design-window policy, not an M6 estimator.

Small slips, planar corrected signals at CoG, nominal geometry and Iz/m.
Columns correspond to [Cf/m, Cr/m]; outputs are [ay, yaw acceleration].
No measured yaw derivative, fit, reference truth or adaptive scaling is used.
"""

from collections import deque
from dataclasses import dataclass, fields
from enum import Enum

import numpy as np

from .bias_feedback import FrameId
from .bias_removal import Signal, _finite_number
from .excitation_gate import ExcitationReason, TemporalExcitationConfig, TemporalExcitationGate, TemporalExcitationResult


@dataclass(frozen=True)
class NominalGeometry:
    lf_m: float
    lr_m: float
    rho_m2: float

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not _finite_number(value) or value <= 0:
                raise ValueError(f"{field.name} must be finite and positive")


@dataclass(frozen=True)
class LateralVelocity:
    frame_id: FrameId
    m3_epoch: int
    signal: Signal


@dataclass(frozen=True)
class RichnessConfig:
    window_s: float
    capacity: int
    min_observations: int
    min_speed_mps: float
    vy_max_age_s: float
    max_skew_s: float
    ay_scale_mps2: float
    yaw_accel_scale_radps2: float
    cf_scale_n_per_rad_kg: float
    cr_scale_n_per_rad_kg: float
    min_strength: float
    min_singular_ratio: float
    min_variation: float

    def __post_init__(self):
        for name in ("capacity", "min_observations"):
            if type(getattr(self, name)) is not int or getattr(self, name) < 2:
                raise ValueError(f"{name} must be an integer >= 2")
        if self.min_observations > self.capacity:
            raise ValueError("minimum observations exceeds capacity")
        for field in fields(self):
            if field.name in ("capacity", "min_observations"):
                continue
            value = getattr(self, field.name)
            if not _finite_number(value) or value <= 0:
                raise ValueError(f"{field.name} must be finite and positive")
        if self.min_singular_ratio > 1:
            raise ValueError("singular ratio must be <= 1")


class RichnessReason(str, Enum):
    OPEN = "richness_open"
    VY_INVALID = "vy_invalid"
    LOW_SPEED = "regressor_low_speed"
    SOURCE_DISCONTINUITY = "observation_source_discontinuity"
    NUMERIC_FAILURE = "richness_numeric_failure"
    WARMUP = "window_warmup"
    WEAK = "weak_information"
    CONDITIONING = "poor_conditioning"
    VARIATION = "insufficient_variation"


@dataclass(frozen=True)
class RichnessResult:
    frame_id: FrameId
    m3_epoch: int
    t: float
    gate_open: bool
    reason: ExcitationReason | RichnessReason
    temporal: TemporalExcitationResult
    observations: int
    observation_added: bool
    oldest_source_t: float | None
    strength: float | None
    singular_ratio: float | None
    variation: float | None
    window_reason: RichnessReason


def physical_design(vx, vy, delta, r, geometry):
    """Physical 2x2 bicycle regressor for [Cf/m, Cr/m]; caller guards vx."""
    af = delta - (vy + geometry.lf_m*r)/vx
    ar = -(vy - geometry.lr_m*r)/vx
    return np.array([[af, ar], [geometry.lf_m*af/geometry.rho_m2,
                                -geometry.lr_m*ar/geometry.rho_m2]])


def scaled_design(vx, vy, delta, r, geometry, config):
    """B = diag(1/output_scales) Phi diag(parameter_scales).

    alpha_f = delta - (vy+lf*r)/vx, alpha_r = -(vy-lr*r)/vx.
    Phi rows: [af, ar], [lf*af/rho, -lr*ar/rho].
    Callers validate inputs and guard vx before division.
    """
    rows = physical_design(vx, vy, delta, r, geometry)
    return (rows / np.array([config.ay_scale_mps2, config.yaw_accel_scale_radps2])[:, None]
            * np.array([config.cf_scale_n_per_rad_kg, config.cr_scale_n_per_rad_kg]))


class InformationRichnessGate:
    """Causal bounded window around an owned temporal gate.

    Only temporal OPEN or explicit eligible DWELL_PENDING can accumulate.
    All five source times (v, delta, r, ay, vy) must advance beyond the last
    accepted observation. Unchanged held samples do not add evidence.
    Regressed sources or changed values at the same source time are invalid.
    Window time is min(source times), not the advancing processing grid.
    """

    def __init__(self, temporal: TemporalExcitationConfig, geometry: NominalGeometry,
                 config: RichnessConfig):
        self._temporal = TemporalExcitationGate(temporal)
        self.geometry, self.config = geometry, config
        self.reset()

    def _clear(self):
        self._window = deque(maxlen=self.config.capacity)
        self._accepted = self._seen = None

    def reset(self):
        self._temporal.reset()
        self._clear()

    def update(self, frame, vy: LateralVelocity | None):
        temporal = self._temporal.update(frame)
        added = False
        strength = ratio = variation = None
        window_reason = RichnessReason.WARMUP

        def result(reason):
            return RichnessResult(frame.frame_id, frame.m3_epoch, frame.t,
                                  temporal.gate_open and reason is RichnessReason.OPEN,
                                  reason, temporal, len(self._window), added,
                                  self._window[0][0] if self._window else None,
                                  strength, ratio, variation, window_reason)

        def invalid(reason):
            self.reset()
            return result(reason)

        eligible = temporal.gate_open or temporal.reason is ExcitationReason.DWELL_PENDING
        if not eligible:
            self._clear()
            return result(temporal.reason)
        signal = vy.signal if vy else None
        if (vy is None or vy.frame_id != frame.frame_id or type(vy.m3_epoch) is not int
                or vy.m3_epoch != frame.m3_epoch or signal is None
                or signal.valid is not True or not _finite_number(signal.value)
                or not _finite_number(signal.source_t)
                or not 0 <= frame.t-signal.source_t <= self.config.vy_max_age_s):
            return invalid(RichnessReason.VY_INVALID)
        signals = [getattr(frame, name).signal for name in ("v", "delta_road", "r_corr", "ay_corr")] + [signal]
        times = tuple(s.source_t for s in signals)
        if max(times)-min(times) > self.config.max_skew_s:
            return invalid(RichnessReason.VY_INVALID)
        if frame.v.signal.value <= self.config.min_speed_mps:
            return invalid(RichnessReason.LOW_SPEED)
        evidence = tuple((s.source_t, s.value) for s in signals)
        if self._seen is not None and any(t < old_t or (t == old_t and value != old_value)
                                         for (t, value), (old_t, old_value) in zip(evidence, self._seen)):
            return invalid(RichnessReason.SOURCE_DISCONTINUITY)
        self._seen = evidence
        while self._window and frame.t-self._window[0][0] > self.config.window_s:
            self._window.popleft()
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if self._accepted is None or all(t > old for t, old in zip(times, self._accepted)):
                    design = scaled_design(frame.v.signal.value, signal.value,
                                           frame.delta_road.signal.value, frame.r_corr.signal.value,
                                           self.geometry, self.config)
                    if not np.isfinite(design).all():
                        raise FloatingPointError("nonfinite design")
                    if frame.t-min(times) <= self.config.window_s:
                        self._window.append((min(times), design))
                        self._accepted, added = times, True
                if self._window:
                    blocks = np.array([block for _, block in self._window])
                    # Normalize per distinct observation, not by column magnitude.
                    singular = np.linalg.svd(blocks.reshape(-1, 2)/np.sqrt(len(blocks)), compute_uv=False)
                    strength = float(singular[-1])
                    ratio = float(singular[-1]/singular[0]) if singular[0] > 0 else 0.
                    variation = float(np.linalg.norm(blocks-blocks.mean(axis=0))/np.sqrt(len(blocks)))
        except (FloatingPointError, OverflowError, ValueError, np.linalg.LinAlgError):
            return invalid(RichnessReason.NUMERIC_FAILURE)
        if len(self._window) < self.config.min_observations:
            window_reason = RichnessReason.WARMUP
        elif strength < self.config.min_strength:
            window_reason = RichnessReason.WEAK
        elif ratio < self.config.min_singular_ratio:
            window_reason = RichnessReason.CONDITIONING
        elif variation < self.config.min_variation:
            window_reason = RichnessReason.VARIATION
        else:
            window_reason = RichnessReason.OPEN
        # Pending can collect and even pass metrics, but cannot authorize.
        return result(window_reason if temporal.gate_open else temporal.reason)
