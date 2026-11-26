"""Minimal physical-unit two-output RLS (FR-C2/FR-C3), no signal producer.

One accepted physical observation applies forgetting once. No parameter or
covariance mutation occurs on a skip/rejection. A new estimator is required
for a new session/sensor/M3 epoch; there is no implicit parameter reset.
"""

from dataclasses import dataclass
from enum import Enum
from typing import Protocol

import numpy as np

from .bias_feedback import FrameId
from .bias_removal import Signal, _finite_number
from .excitation_gate import ExcitationFrame
from .excitation_richness import LateralVelocity, NominalGeometry, RichnessResult, physical_design


class M5Context(Protocol):
    decision: RichnessResult
    frame: ExcitationFrame
    vy: LateralVelocity | None


@dataclass(frozen=True)
class RegressionObservation:
    frame_id: FrameId
    m3_epoch: int
    t: float
    source_times: tuple[float, ...]  # v, delta_road, r_corr, ay_corr, vy evidence
    ay_corr: Signal                # Identical to the sample supplied to M5.
    yaw_accel: Signal              # rad/s2; supplied upstream, never differentiated here.


@dataclass(frozen=True)
class RLSConfig:
    forgetting: float
    initial_covariance: tuple[tuple[float, float], tuple[float, float]]
    measurement_variances: tuple[float, float]  # (m/s2)^2, (rad/s2)^2
    lower_bounds: tuple[float, float]
    upper_bounds: tuple[float, float]
    min_speed_mps: float
    max_age_s: float
    max_skew_s: float

    def __post_init__(self):
        if not _finite_number(self.forgetting) or not 0 < self.forgetting <= 1:
            raise ValueError("forgetting must be in (0,1]")
        for name in ("min_speed_mps", "max_age_s", "max_skew_s"):
            if not _finite_number(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"{name} must be finite and positive")
        for name in ("measurement_variances", "lower_bounds", "upper_bounds"):
            values = getattr(self, name)
            if len(values) != 2 or any(not _finite_number(v) or v <= 0 for v in values):
                raise ValueError(f"{name} requires two finite positive values")
        if any(lo >= hi for lo, hi in zip(self.lower_bounds, self.upper_bounds)):
            raise ValueError("bounds must have lower < upper")
        _validate_covariance(np.array(self.initial_covariance, dtype=float))


def _validate_covariance(p):
    if p.shape != (2, 2) or not np.isfinite(p).all() or not np.allclose(p, p.T, rtol=0, atol=1e-12):
        raise ValueError("finite symmetric 2x2 covariance required")
    try:
        np.linalg.cholesky(p)
    except np.linalg.LinAlgError as error:
        raise ValueError("positive definite covariance required") from error


class RLSReason(str, Enum):
    UPDATED = "updated"
    GATE_CLOSED = "gate_closed"
    NO_NEW_OBSERVATION = "no_new_m5_observation"
    REPLAY = "duplicate_or_backward_frame"
    IDENTITY = "identity_mismatch"
    OBSERVATION = "invalid_or_misaligned_observation"
    SOURCE = "held_or_reused_source"
    BOUNDS = "candidate_out_of_bounds"
    NUMERIC = "invalid_candidate"


@dataclass(frozen=True)
class RLSResult:
    updated: bool
    reason: RLSReason
    update_count: int
    theta: tuple[float, float]
    covariance: tuple[tuple[float, float], tuple[float, float]]


class CorneringRLS:
    def __init__(self, nominal, config: RLSConfig):
        self.config = config
        self.geometry = NominalGeometry(nominal.lf_m, nominal.lr_m, nominal.inertia_kgm2/nominal.mass_kg)
        self._theta = np.array([nominal.cf_n_per_rad/nominal.mass_kg, nominal.cr_n_per_rad/nominal.mass_kg])
        self._p = np.array(config.initial_covariance, dtype=float)
        if not self._in_bounds(self._theta):
            raise ValueError("nominal ratios outside configured bounds")
        self._identity = self._cycle = self._time = self._sources = None
        self._count = 0

    def _in_bounds(self, theta):
        return bool(np.all(theta >= self.config.lower_bounds) and np.all(theta <= self.config.upper_bounds))

    def result(self, reason=RLSReason.GATE_CLOSED):
        return RLSResult(reason is RLSReason.UPDATED, reason, self._count,
                         tuple(map(float, self._theta)), tuple(tuple(map(float, row)) for row in self._p))

    def update(self, m5: M5Context, observation: RegressionObservation | None):
        d, frame = m5.decision, m5.frame
        if (d.frame_id != frame.frame_id or d.m3_epoch != frame.m3_epoch or d.t != frame.t
                or not isinstance(frame.frame_id, FrameId) or not _finite_number(frame.t)
                or type(frame.m3_epoch) is not int or frame.m3_epoch < 0):
            return self.result(RLSReason.IDENTITY)
        identity = (frame.frame_id.session_id, frame.frame_id.sensor_epoch, frame.m3_epoch)
        if self._identity is None:
            self._identity = identity
        if identity != self._identity:
            return self.result(RLSReason.IDENTITY)
        if self._cycle is not None and (frame.frame_id.cycle_id <= self._cycle or frame.t <= self._time):
            return self.result(RLSReason.REPLAY)
        # Consume the current frame even when skipped/rejected: never backfill it.
        self._cycle, self._time = frame.frame_id.cycle_id, frame.t
        if d.gate_open is not True:
            return self.result(RLSReason.GATE_CLOSED)
        if d.observation_added is not True:
            return self.result(RLSReason.NO_NEW_OBSERVATION)
        vy = m5.vy
        obs = observation
        if (obs is None or obs.frame_id != frame.frame_id or type(obs.m3_epoch) is not int
                or obs.m3_epoch != frame.m3_epoch or not _finite_number(obs.t) or obs.t != frame.t
                or vy is None or vy.frame_id != frame.frame_id or vy.m3_epoch != frame.m3_epoch):
            return self.result(RLSReason.OBSERVATION)
        inputs = [getattr(frame, name) for name in ("v", "delta_road", "r_corr", "ay_corr")]
        if any(item is None or item.signal is None for item in inputs):
            return self.result(RLSReason.OBSERVATION)
        signals = [item.signal for item in inputs]+[vy.signal]
        if any(s is None or s.valid is not True or not _finite_number(s.value)
               or not _finite_number(s.source_t) or not 0 <= frame.t-s.source_t <= self.config.max_age_s
               for s in signals+[obs.ay_corr, obs.yaw_accel]):
            return self.result(RLSReason.OBSERVATION)
        sources = tuple(s.source_t for s in signals)
        if (obs.source_times != sources or obs.ay_corr != frame.ay_corr.signal
                or obs.yaw_accel.source_t != obs.ay_corr.source_t
                or max(sources)-min(sources) > self.config.max_skew_s
                or frame.v.signal.value <= self.config.min_speed_mps):
            return self.result(RLSReason.OBSERVATION)
        if self._sources is not None and any(t <= old for t, old in zip(sources, self._sources)):
            return self.result(RLSReason.SOURCE)
        # Consume source evidence even on a rejected candidate; never retry it.
        self._sources = sources
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                phi = physical_design(frame.v.signal.value, vy.signal.value,
                                      frame.delta_road.signal.value, frame.r_corr.signal.value, self.geometry)
                y = np.array([obs.ay_corr.value, obs.yaw_accel.value])
                noise = np.diag(self.config.measurement_variances)
                prior = self._p/self.config.forgetting  # ONCE for the two-row observation.
                innovation_cov = noise+phi @ prior @ phi.T
                gain = np.linalg.solve(innovation_cov, phi @ prior).T
                theta = self._theta+gain @ (y-phi @ self._theta)
                residual = np.eye(2)-gain @ phi
                p = residual @ prior @ residual.T+gain @ noise @ gain.T
                p = (p+p.T)/2
                if not np.isfinite(theta).all():
                    raise ValueError("nonfinite theta")
                _validate_covariance(p)
                if not self._in_bounds(theta):
                    return self.result(RLSReason.BOUNDS)
        except (ValueError, FloatingPointError, OverflowError, np.linalg.LinAlgError):
            return self.result(RLSReason.NUMERIC)
        # Atomic commit: no state mutation before BOTH candidates passed.
        self._theta, self._p = theta, p
        self._count += 1
        return self.result(RLSReason.UPDATED)
