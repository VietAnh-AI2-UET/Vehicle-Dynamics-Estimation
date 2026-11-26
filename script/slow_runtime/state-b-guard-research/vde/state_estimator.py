"""Conditional planar bicycle EKF, PRD 0.7 M3 milestone 1.

State order is (vy [m/s], r [rad/s], TOTAL gyro bias [rad/s]). Positive y
and yaw are left/CCW at the CoG. Speed is body-longitudinal, not GPS speed
magnitude. No bank, grade, roll or acceleration-bias estimate is available.
The caller must establish the stated model assumptions outside this filter.
All numeric configuration is explicit; none is a production calibration.
"""

from dataclasses import dataclass, fields
from enum import Enum
from math import atan2, isfinite

import numpy as np

from .bias_removal import Signal, _signal_reason
from .bias_feedback import (
    AxisBiasEstimate, AxisFeedback, BiasFeedback, BiasSeed, CorrectionSchema,
    EvidenceRef, EvidenceSignal, FeedbackAction, FeedbackSchema, M3BiasInput,
    FrameId, RevocationReason, UncertaintyKind,
)


@dataclass(frozen=True)
class NominalVehicleParameters:
    mass_kg: float
    inertia_kgm2: float
    lf_m: float
    lr_m: float
    cf_n_per_rad: float
    cr_n_per_rad: float
    steering_ratio: float

    def __post_init__(self):
        if any(not _positive(getattr(self, f.name)) for f in fields(self)):
            raise ValueError("all nominal parameters must be finite and positive")


@dataclass(frozen=True)
class ModelAssumptions:
    planar_road_negligible_roll: bool
    calibrated_steering: bool
    body_aligned_gyro: bool
    longitudinal_speed_at_cog: bool
    nominal_parameters_applicable: bool

    @property
    def supported(self):
        return all(getattr(self, f.name) is True for f in fields(self))


@dataclass(frozen=True)
class EKFConfig:
    coordinate_contract: str
    period_s: float
    timestamp_tolerance_s: float
    control_max_age_s: float
    yaw_max_delay_s: float
    information_max_age_s: float
    min_speed_mps: float
    max_speed_mps: float
    max_road_steer_rad: float
    max_tire_slip_rad: float
    max_sideslip_rad: float
    max_lateral_accel_mps2: float
    initial_state: tuple[float, float, float]
    initial_covariance: tuple[tuple[float, float, float], ...]
    process_spectral_density: tuple[float, float, float]
    yaw_variance: float
    innovation_nis_limit: float
    min_yaw_updates: int
    min_information_span_s: float
    variance_caps: tuple[float, float, float]
    max_abs_yaw_bias_radps: float
    observability_scales: tuple[float, float, float]
    observability_min_singular: float
    covariance_tolerance: float

    def __post_init__(self):
        if not isinstance(self.coordinate_contract, str) or not self.coordinate_contract:
            raise ValueError("coordinate contract required")
        for name in ("period_s", "control_max_age_s", "information_max_age_s",
                     "min_speed_mps", "max_speed_mps", "max_road_steer_rad",
                     "max_tire_slip_rad", "max_sideslip_rad", "max_lateral_accel_mps2",
                     "yaw_variance", "innovation_nis_limit", "min_information_span_s",
                     "max_abs_yaw_bias_radps", "observability_min_singular", "covariance_tolerance"):
            if not _positive(getattr(self, name)):
                raise ValueError(f"{name} must be positive and finite")
        for name in ("timestamp_tolerance_s", "yaw_max_delay_s"):
            if not _number(getattr(self, name)) or getattr(self, name) < 0:
                raise ValueError(f"{name} must be nonnegative and finite")
        if self.timestamp_tolerance_s >= self.period_s / 2:
            raise ValueError("timestamp tolerance must distinguish adjacent cycles")
        if self.min_speed_mps >= self.max_speed_mps:
            raise ValueError("invalid speed envelope")
        if type(self.min_yaw_updates) is not int or self.min_yaw_updates < 3:
            raise ValueError("at least three distinct updates required")
        for name in ("initial_state", "process_spectral_density", "variance_caps", "observability_scales"):
            values = getattr(self, name)
            if len(values) != 3 or any(not _number(v) for v in values):
                raise ValueError(f"{name} requires three finite values")
            if name != "initial_state" and any(v <= 0 for v in values):
                raise ValueError(f"{name} must be positive")
        _covariance(self.initial_covariance, self.covariance_tolerance, strict=True)


@dataclass(frozen=True)
class EKFInput:
    """M2-issued measurements plus synchronized ego controls, all in SI."""
    bias_input: M3BiasInput
    longitudinal_speed: Signal | None
    steering_wheel_angle: Signal | None


class EKFHealth(str, Enum):
    INITIALIZING = "initializing"
    TRACKING = "tracking"
    PREDICT_ONLY = "predict_only"
    LOW_SPEED = "low_speed"
    UNSUPPORTED = "unsupported"
    NUMERICAL_FAILURE = "numerical_failure"


@dataclass(frozen=True)
class EKFResult:
    frame_id: FrameId
    t: float
    health: EKFHealth
    reason: str
    state: tuple[float, float, float]
    covariance: tuple[tuple[float, float, float], ...]
    lateral_valid: bool
    vy_mps: float | None
    yaw_rate_radps: float | None
    sideslip_rad: float | None
    sideslip_variance: float | None
    yaw_bias_valid: bool
    total_yaw_bias_radps: float | None
    yaw_update_used: bool
    yaw_update_count: int
    information_t: float | None
    innovation: float | None
    innovation_variance: float | None
    nis: float | None
    observability_min_singular: float | None
    feedback: BiasFeedback
    # Explicitly unsupported axes/states; no zero-valued pseudo-estimates.
    ax_bias: None = None
    ay_bias: None = None
    bank_rad: None = None
    grade_rad: None = None
    ax_bias_valid: bool = False
    ay_bias_valid: bool = False
    bank_valid: bool = False
    grade_valid: bool = False


def _number(value):
    return isinstance(value, (float, int)) and not isinstance(value, bool) and isfinite(value)


def _positive(value):
    return _number(value) and value > 0


def _covariance(value, tolerance, *, strict=False):
    p = np.asarray(value, dtype=float)
    if p.shape != (3, 3) or not np.isfinite(p).all():
        raise ValueError("finite 3x3 covariance required")
    if not np.allclose(p, p.T, rtol=0, atol=tolerance):
        raise ValueError("covariance must be symmetric")
    eig = np.linalg.eigvalsh(p)
    invalid = eig[0] <= 0 if strict else eig[0] < -tolerance
    if invalid:
        raise ValueError("invalid covariance eigenvalues")
    return p.copy()


def bicycle_dynamics(state, speed, road_steer, nominal):
    """Continuous dynamics and analytic Jacobian; requires positive speed.

    Linear axle stiffness with geometric slip angles; small-steer body-force
    approximation. The operating-envelope gate limits use of this baseline.
    """
    if not _positive(speed):
        raise ValueError("bicycle dynamics requires positive longitudinal speed")
    vy, r, _ = state
    p = nominal
    front = vy + p.lf_m * r
    rear = vy - p.lr_m * r
    af = road_steer - atan2(front, speed)
    ar = -atan2(rear, speed)
    ff, fr = p.cf_n_per_rad * af, p.cr_n_per_rad * ar
    ay = (ff + fr) / p.mass_kg
    f = np.array([ay - speed * r, (p.lf_m * ff - p.lr_m * fr) / p.inertia_kgm2, 0.0])
    df = -speed / (speed * speed + front * front)
    dr = -speed / (speed * speed + rear * rear)
    a = np.zeros((3, 3))
    a[0, 0] = (p.cf_n_per_rad * df + p.cr_n_per_rad * dr) / p.mass_kg
    a[0, 1] = (p.cf_n_per_rad * p.lf_m * df - p.cr_n_per_rad * p.lr_m * dr) / p.mass_kg - speed
    a[1, 0] = (p.lf_m * p.cf_n_per_rad * df - p.lr_m * p.cr_n_per_rad * dr) / p.inertia_kgm2
    a[1, 1] = (p.lf_m**2 * p.cf_n_per_rad * df + p.lr_m**2 * p.cr_n_per_rad * dr) / p.inertia_kgm2
    return f, a, (af, ar, ay)


def bicycle_step(state, speed, road_steer, dt, nominal):
    """RK4 prediction and derivative of that same discrete mapping."""
    eye = np.eye(3)
    k1, a1, _ = bicycle_dynamics(state, speed, road_steer, nominal)
    k2, a2, _ = bicycle_dynamics(state + dt / 2 * k1, speed, road_steer, nominal)
    d2 = a2 @ (eye + dt / 2 * a1)
    k3, a3, _ = bicycle_dynamics(state + dt / 2 * k2, speed, road_steer, nominal)
    d3 = a3 @ (eye + dt / 2 * d2)
    k4, a4, _ = bicycle_dynamics(state + dt * k3, speed, road_steer, nominal)
    d4 = a4 @ (eye + dt * d3)
    return (state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4),
            eye + dt / 6 * (a1 + 2 * d2 + 2 * d3 + d4))


class VehicleStateEKF:
    """Serial, bounded-state filter; protocol discontinuities require reset.

    Construct a new instance on a coordinated global/sensor/M3 reset. A seed
    is consumed only at construction; its covariance is a declared prior.
    Measurements already consumed by M2 initialization are never re-used.
    """

    def __init__(self, nominal: NominalVehicleParameters, config: EKFConfig,
                 assumptions: ModelAssumptions, *, session_id: str,
                 sensor_epoch: int, m3_epoch: int, seed: BiasSeed | None = None):
        FrameId(session_id, sensor_epoch, 0)
        if type(m3_epoch) is not int or m3_epoch < 0:
            raise ValueError("nonnegative M3 epoch required")
        self.nominal, self.config, self.assumptions = nominal, config, assumptions
        self.session_id, self.sensor_epoch, self.m3_epoch = session_id, sensor_epoch, m3_epoch
        self._x = np.array(config.initial_state, dtype=float)
        self._p = _covariance(config.initial_covariance, config.covariance_tolerance, strict=True)
        self._seed_id = None
        self._t = None
        self._cycle = None
        self._last_yaw_source = None
        if seed is not None:
            fid = seed.through_frame
            if (fid.session_id != session_id or fid.sensor_epoch != sensor_epoch
                    or seed.seed_id.m3_epoch != m3_epoch or seed.seed_id.through_frame != fid
                    or not _number(seed.state_t) or not _number(seed.r_last_source_t)
                    or seed.r_last_source_t > seed.state_t
                    or seed.r.valid is not True or seed.r.observable is not True
                    or seed.r.uncertainty_kind is not UncertaintyKind.MODEL_PRIOR
                    or not _number(seed.r.value) or not _positive(seed.r.variance)
                    or abs(seed.r.value) > config.max_abs_yaw_bias_radps):
                raise ValueError("incompatible initial yaw seed")
            self._seed_id = seed.seed_id
            self._x[2] = seed.r.value
            self._p[2, 2] = seed.r.variance
            # Preserve declared cross-covariances; reject incompatible priors.
            _covariance(self._p, config.covariance_tolerance, strict=True)
            self._t = seed.state_t
            self._last_yaw_source = seed.r_last_source_t
        self._previous_control = None
        self._controls = {}
        self._first_info = self._information_t = None
        self._updates = self._sequence = self._information_seq = 0
        self._failed = False

    def _controls_at(self, sample):
        frame = sample.bias_input.measurements
        values = []
        for name, signal in (("v", sample.longitudinal_speed), ("steering", sample.steering_wheel_angle)):
            reason = _signal_reason(name, signal, frame.t, self.config.control_max_age_s,
                                    self._controls.get(name))
            if reason is not None:
                return None, f"{name}:{reason.value}"
            values.append(float(signal.value))
        for name, signal in (("v", sample.longitudinal_speed), ("steering", sample.steering_wheel_angle)):
            self._controls[name] = (signal.source_t, signal.value)
        speed, wheel = values
        delta = wheel / self.nominal.steering_ratio
        if speed < self.config.min_speed_mps:
            return None, "low_or_reverse_speed"
        if speed > self.config.max_speed_mps or abs(delta) > self.config.max_road_steer_rad:
            return None, "control_outside_envelope"
        return (speed, delta), None

    def _protocol(self, sample):
        inp, c = sample.bias_input, self.config
        f = inp.measurements
        fid = f.frame_id
        if (f.schema is not CorrectionSchema.WITH_OFFSET_SI_V1
                or f.coordinate_contract != c.coordinate_contract
                or fid.session_id != self.session_id or fid.sensor_epoch != self.sensor_epoch
                or inp.m3_epoch != self.m3_epoch or f.m3_epoch != self.m3_epoch
                or inp.seed_id != self._seed_id):
            raise ValueError("M3 identity/schema mismatch; coordinated reset required")
        if not _number(f.t) or (self._cycle is not None and fid.cycle_id != self._cycle + 1):
            raise ValueError("nonconsecutive frame; coordinated reset required")
        if self._t is not None:
            dt = f.t - self._t
            same_seed_time = (self._cycle is None and self._seed_id is not None
                              and abs(dt) <= c.timestamp_tolerance_s)
            if abs(dt - (0 if same_seed_time else c.period_s)) > c.timestamp_tolerance_s:
                raise ValueError("timestamp discontinuity; coordinated reset required")
        if self._seed_id is not None and self._cycle is None:
            through = self._seed_id.through_frame.cycle_id
            if fid.cycle_id < through:
                raise ValueError("seed cannot initialize a frame preceding its evidence barrier")
            if fid.cycle_id == through and not inp.bootstrap_barrier:
                raise ValueError("seed bootstrap barrier required")
        axis = f.r
        if axis.sample_valid:
            if (axis.raw is None or not _number(axis.raw.value) or not _number(axis.raw.source_t)
                    or axis.raw.valid is not True or not _number(axis.applied_offset)
                    or not _number(axis.corrected_value)
                    or axis.corrected_value != axis.raw.value - axis.applied_offset):
                raise ValueError("inconsistent M2 correction metadata")
        rrefs = [ref for ref in inp.update_sources if ref.signal is EvidenceSignal.R]
        if len(rrefs) > 1:
            raise ValueError("duplicate yaw update grants")
        if rrefs:
            ref = rrefs[0]
            if (not isinstance(ref, EvidenceRef) or ref.frame_id != fid or axis.raw is None
                    or ref.source_t != axis.raw.source_t):
                raise ValueError("yaw evidence must reference the issued current raw sample")
        return rrefs[0] if rrefs else None

    def update(self, sample: EKFInput) -> EKFResult:
        ref = self._protocol(sample)
        inp, c = sample.bias_input, self.config
        f = inp.measurements
        dt = 0 if self._t is None else f.t - self._t
        control, reason = self._controls_at(sample)
        domain = control is not None and self.assumptions.supported
        if not self.assumptions.supported:
            reason = "model_assumptions_unconfirmed"
        if self._failed:
            reason = "numerical_failure_reset_required"
        used = False
        innovation = innovation_variance = nis = singular = None
        last_x, last_p = self._x.copy(), self._p.copy()
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if not self._failed:
                    if dt > 0:
                        if self._previous_control is not None and domain:
                            self._x, phi = bicycle_step(self._x, *self._previous_control, dt, self.nominal)
                            self._p = phi @ self._p @ phi.T
                        self._p += np.diag(c.process_spectral_density) * dt
                    if domain:
                        _, phi = bicycle_step(self._x, *control, c.period_s, self.nominal)
                        h = np.array([0., 1., 1.])
                        obs = np.vstack((h, h @ phi, h @ phi @ phi)) @ np.diag(c.observability_scales)
                        singular = float(np.linalg.svd(obs, compute_uv=False)[-1])
                        _, _, envelope = bicycle_dynamics(self._x, *control, self.nominal)
                        af, ar, ay = envelope
                        if (max(abs(af), abs(ar)) > c.max_tire_slip_rad
                                or abs(atan2(self._x[0], control[0])) > c.max_sideslip_rad
                                or abs(ay) > c.max_lateral_accel_mps2):
                            domain, reason = False, "state_outside_envelope"
                        elif singular < c.observability_min_singular:
                            domain, reason = False, "local_observability_deficient"
                    fresh_grant = (ref is not None and (self._last_yaw_source is None
                                   or ref.source_t > self._last_yaw_source))
                    if fresh_grant:
                        # Consume even rejected grants; never recycle their evidence.
                        self._last_yaw_source = ref.source_t
                    eligible = (fresh_grant and not inp.bootstrap_barrier and domain and f.r.sample_valid
                                and 0 <= f.t - ref.source_t <= c.yaw_max_delay_s + c.timestamp_tolerance_s)
                    if eligible:
                        h = np.array([0., 1., 1.])
                        prediction = self._x[1] + self._x[2] - f.r.applied_offset
                        innovation = float(f.r.corrected_value - prediction)
                        innovation_variance = float(h @ self._p @ h + c.yaw_variance)
                        nis = innovation**2 / innovation_variance
                        if nis <= c.innovation_nis_limit:
                            gain = self._p @ h / innovation_variance
                            self._x += gain * innovation
                            residual = np.eye(3) - np.outer(gain, h)
                            self._p = residual @ self._p @ residual.T + np.outer(gain, gain) * c.yaw_variance
                            used = True
                            if (self._information_t is not None
                                    and ref.source_t - self._information_t > c.information_max_age_s + c.timestamp_tolerance_s):
                                self._updates = 0
                                self._first_info = None
                            self._information_t = ref.source_t
                            if self._first_info is None:
                                self._first_info = ref.source_t
                            self._updates += 1
                            self._information_seq += 1
                        else:
                            reason = "yaw_innovation_rejected"
                    elif domain:
                        reason = "no_eligible_new_yaw_observation"
                    self._p = (self._p + self._p.T) / 2
                    _covariance(self._p, c.covariance_tolerance)
                    if not np.isfinite(self._x).all():
                        raise FloatingPointError("nonfinite state")
                    if domain:
                        _, _, (af, ar, ay) = bicycle_dynamics(self._x, *control, self.nominal)
                        if (max(abs(af), abs(ar)) > c.max_tire_slip_rad
                                or abs(atan2(self._x[0], control[0])) > c.max_sideslip_rad
                                or abs(ay) > c.max_lateral_accel_mps2):
                            domain, reason = False, "posterior_outside_envelope"
        except (FloatingPointError, OverflowError, ValueError, np.linalg.LinAlgError):
            self._x, self._p, self._failed = last_x, last_p, True
            domain, used, reason = False, False, "numerical_failure_reset_required"
        if not domain:
            # Returning from an unsupported interval needs new qualification.
            self._updates = 0
            self._first_info = self._information_t = None
        recent = self._information_t is not None and f.t - self._information_t <= c.information_max_age_s + c.timestamp_tolerance_s
        qualified = (domain and not self._failed and recent and self._updates >= c.min_yaw_updates
                     and self._information_t - self._first_info + c.timestamp_tolerance_s >= c.min_information_span_s)
        lateral_valid = bool(qualified and all(self._p[i, i] <= c.variance_caps[i] for i in (0, 1)))
        bias_valid = bool(qualified and self._p[2, 2] <= c.variance_caps[2]
                          and abs(self._x[2]) <= c.max_abs_yaw_bias_radps)
        if self._failed:
            health = EKFHealth.NUMERICAL_FAILURE
        elif reason == "low_or_reverse_speed":
            health = EKFHealth.LOW_SPEED
        elif not domain:
            health = EKFHealth.UNSUPPORTED
        elif lateral_valid and bias_valid:
            health = EKFHealth.TRACKING if used else EKFHealth.PREDICT_ONLY
        else:
            health = EKFHealth.INITIALIZING
        feedback = self._feedback(f, bias_valid, used, ref)
        speed = control[0] if control is not None else None
        beta = atan2(self._x[0], speed) if lateral_valid else None
        beta_var = ((speed / (speed**2 + self._x[0]**2))**2 * self._p[0, 0]) if lateral_valid else None
        self._previous_control = control if domain and not self._failed else None
        self._t, self._cycle = f.t, f.frame_id.cycle_id
        return EKFResult(f.frame_id, f.t, health, reason or "accepted_yaw_update",
                         tuple(map(float, self._x)), tuple(tuple(map(float, row)) for row in self._p),
                         lateral_valid, float(self._x[0]) if lateral_valid else None,
                         float(self._x[1]) if lateral_valid else None, beta,
                         float(beta_var) if beta_var is not None else None,
                         bias_valid, float(self._x[2]) if bias_valid else None,
                         used, self._updates, self._information_t, innovation,
                         innovation_variance, nis, singular, feedback)

    def _feedback(self, frame, valid, used, ref):
        self._sequence += 1
        unknown = AxisBiasEstimate(None, False, False, None, UncertaintyKind.UNKNOWN, None, None)
        revoke = AxisFeedback(FeedbackAction.REVOKE, unknown, RevocationReason.UNOBSERVABLE)
        if valid and used:
            yaw = AxisFeedback(FeedbackAction.ESTIMATE, AxisBiasEstimate(
                float(self._x[2]), True, True, float(self._p[2, 2]),
                UncertaintyKind.FILTER_COVARIANCE, self._information_t, self._information_seq, (ref,)))
        elif valid:
            yaw = AxisFeedback(FeedbackAction.NO_UPDATE, unknown)
        else:
            yaw = AxisFeedback(FeedbackAction.REVOKE, unknown,
                               RevocationReason.FILTER_INVALID if self._failed else RevocationReason.UNOBSERVABLE)
        cycle = frame.frame_id.cycle_id
        return BiasFeedback(FeedbackSchema.TOTAL_RAW_SI_V1, frame.coordinate_contract,
                            self.m3_epoch, self._sequence, frame.frame_id, frame.t,
                            cycle, cycle + 1, frame.offset_versions, yaw, revoke, revoke)
