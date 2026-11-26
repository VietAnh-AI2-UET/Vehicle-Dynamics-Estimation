"""Standalone M5 threshold baseline (FR-C1/FR-C4), called every 0.01 s.

SI at CoG: x forward, y left, yaw CCW. Speed is longitudinal velocity;
delta_road is already road-wheel radians. ay_corr is SIGNED, positive left.
The caller schedules frames and supplies trustworthy correction declarations;
this stateless gate neither corrects measurements nor accesses reference data.
Current M2/M3 raw ay pass-through cannot declare BANK_AND_BIAS_REMOVED.
"""

from dataclasses import dataclass, fields, replace
from enum import Enum

from .bias_feedback import FrameId
from .bias_removal import Signal, _finite_number
from .state_estimator import EKFHealth


class InputStatus(str, Enum):
    RAW = "raw"
    NORMALIZED = "normalized"
    YAW_BIAS_REMOVED = "yaw_bias_removed"
    BANK_AND_BIAS_REMOVED = "bank_and_bias_removed"


@dataclass(frozen=True)
class Correction:
    """Approval of the correction ALREADY applied, including approved zero.

    offset is total removed in the channel's SI units; information_t is the
    original correction evidence time, never refreshed just by holding it.
    For ay, approval covers BOTH bank gravity projection and sensor bias.
    """

    approved: bool
    offset: float | None
    information_t: float | None


@dataclass(frozen=True)
class GateInput:
    signal: Signal | None
    status: InputStatus
    correction: Correction | None = None


@dataclass(frozen=True)
class M3Validity:
    frame_id: FrameId
    m3_epoch: int
    t: float
    health: EKFHealth
    lateral_valid: bool
    yaw_bias_valid: bool


@dataclass(frozen=True)
class ExcitationFrame:
    frame_id: FrameId
    m3_epoch: int
    t: float
    v: GateInput | None
    delta_road: GateInput | None
    r_corr: GateInput | None
    ay_corr: GateInput | None
    m3: M3Validity | None


@dataclass(frozen=True)
class ExcitationConfig:
    # Required experiment choices in seconds; no production timing defaults.
    v_max_age_s: float
    delta_road_max_age_s: float
    r_corr_max_age_s: float
    ay_corr_max_age_s: float
    correction_max_age_s: float
    max_skew_s: float
    timestamp_tolerance_s: float
    speed_threshold_mps: float = 8.0
    ay_threshold_mps2: float = 1.0

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{field.name} must be finite and nonnegative")
        if self.timestamp_tolerance_s >= .005:
            raise ValueError("timestamp tolerance must distinguish 10 ms cycles")


class ExcitationReason(str, Enum):
    OPEN = "open"
    DWELL_PENDING = "dwell_pending"
    IDENTITY_CHANGED = "identity_changed"
    CYCLE_DISCONTINUITY = "cycle_discontinuity"
    TIME_DISCONTINUITY = "time_discontinuity"
    INVALID_FRAME = "invalid_frame"
    MISSING_INPUT = "missing_input"
    INVALID_INPUT = "invalid_input"
    NON_FINITE = "non_finite"
    FUTURE_SAMPLE = "future_sample"
    STALE_INPUT = "stale_input"
    INPUT_STATUS = "input_status"
    EXCESSIVE_SKEW = "excessive_skew"
    CORRECTION_UNAVAILABLE = "correction_unavailable"
    CORRECTION_INVALID = "correction_invalid"
    CORRECTION_FUTURE = "correction_future"
    CORRECTION_EXPIRED = "correction_expired"
    M3_UNAVAILABLE = "m3_unavailable"
    M3_FRAME_MISMATCH = "m3_frame_mismatch"
    M3_PREDICT_ONLY = "m3_predict_only"
    M3_INVALID = "m3_invalid"
    SPEED_THRESHOLD = "speed_threshold"
    AY_THRESHOLD = "ay_threshold"


@dataclass(frozen=True)
class InputDiagnostic:
    name: str
    age_s: float | None
    max_age_s: float
    status: InputStatus | None
    correction_age_s: float | None


@dataclass(frozen=True)
class ExcitationResult:
    frame_id: FrameId
    t: float
    gate_open: bool
    reason: ExcitationReason
    blocking_input: str | None
    inputs: tuple[InputDiagnostic, ...]
    skew_s: float | None
    speed_exceeded: bool | None
    ay_exceeded: bool | None


_CHANNELS = ("v", "delta_road", "r_corr", "ay_corr")
_STATUSES = (InputStatus.NORMALIZED, InputStatus.NORMALIZED,
             InputStatus.YAW_BIAS_REMOVED, InputStatus.BANK_AND_BIAS_REMOVED)


def evaluate_excitation(frame: ExcitationFrame, config: ExcitationConfig) -> ExcitationResult:
    """Evaluate only this frame; previous open results confer no permission.

    Precedence: frame -> each channel's measurement health/time/status in
    v/delta/r/ay order -> skew -> r/ay correction -> M3 -> speed -> signed ay.
    Age/skew limits are inclusive; excitation thresholds are strictly >.
    timestamp_tolerance_s applies only to M3 same-frame time comparison.
    No dwell, hysteresis, cadence repair or interpolation is performed.
    """
    diagnostics = []
    for name in _CHANNELS:
        item = getattr(frame, name)
        signal = item.signal if item else None
        correction = item.correction if item else None
        age = (frame.t - signal.source_t if signal and _finite_number(signal.source_t)
               and _finite_number(frame.t) else None)
        correction_age = (frame.t - correction.information_t if correction
                          and _finite_number(correction.information_t)
                          and _finite_number(frame.t) else None)
        diagnostics.append(InputDiagnostic(name, age, getattr(config, name + "_max_age_s"),
                                           item.status if item else None, correction_age))
    skew = None
    speed_ok = ay_ok = None

    def result(reason, blocking=None):
        return ExcitationResult(frame.frame_id, frame.t, reason is ExcitationReason.OPEN,
                                reason, blocking, tuple(diagnostics), skew, speed_ok, ay_ok)

    if (not isinstance(frame.frame_id, FrameId) or not _finite_number(frame.t)
            or type(frame.m3_epoch) is not int or frame.m3_epoch < 0):
        return result(ExcitationReason.INVALID_FRAME, "frame")
    for name, expected, diagnostic in zip(_CHANNELS, _STATUSES, diagnostics):
        item = getattr(frame, name)
        signal = item.signal if item else None
        if signal is None or signal.value is None or signal.source_t is None:
            return result(ExcitationReason.MISSING_INPUT, name)
        if signal.valid is not True:
            return result(ExcitationReason.INVALID_INPUT, name)
        if not _finite_number(signal.value) or not _finite_number(signal.source_t):
            return result(ExcitationReason.NON_FINITE, name)
        if diagnostic.age_s < 0:
            return result(ExcitationReason.FUTURE_SAMPLE, name)
        if diagnostic.age_s > diagnostic.max_age_s:
            return result(ExcitationReason.STALE_INPUT, name)
        if item.status is not expected:
            return result(ExcitationReason.INPUT_STATUS, name)
    times = [getattr(frame, name).signal.source_t for name in _CHANNELS]
    skew = max(times) - min(times)
    if skew > config.max_skew_s:
        return result(ExcitationReason.EXCESSIVE_SKEW, "signals")
    for name in ("r_corr", "ay_corr"):
        correction = getattr(frame, name).correction
        if correction is None or correction.approved is not True:
            return result(ExcitationReason.CORRECTION_UNAVAILABLE, name)
        if not _finite_number(correction.offset) or not _finite_number(correction.information_t):
            return result(ExcitationReason.CORRECTION_INVALID, name)
        age = frame.t - correction.information_t
        if age < 0:
            return result(ExcitationReason.CORRECTION_FUTURE, name)
        if age > config.correction_max_age_s:
            return result(ExcitationReason.CORRECTION_EXPIRED, name)
    m3 = frame.m3
    if m3 is None:
        return result(ExcitationReason.M3_UNAVAILABLE, "m3")
    if (m3.frame_id != frame.frame_id or type(m3.m3_epoch) is not int
            or m3.m3_epoch != frame.m3_epoch or not _finite_number(m3.t)
            or abs(m3.t - frame.t) > config.timestamp_tolerance_s):
        return result(ExcitationReason.M3_FRAME_MISMATCH, "m3")
    if m3.health is EKFHealth.PREDICT_ONLY:
        return result(ExcitationReason.M3_PREDICT_ONLY, "m3")
    if (m3.health is not EKFHealth.TRACKING or m3.lateral_valid is not True
            or m3.yaw_bias_valid is not True):
        return result(ExcitationReason.M3_INVALID, "m3")
    speed_ok = frame.v.signal.value > config.speed_threshold_mps
    ay_ok = frame.ay_corr.signal.value > config.ay_threshold_mps2
    if not speed_ok:
        return result(ExcitationReason.SPEED_THRESHOLD, "v")
    if not ay_ok:
        return result(ExcitationReason.AY_THRESHOLD, "ay_corr")
    return result(ExcitationReason.OPEN)


@dataclass(frozen=True)
class TemporalExcitationConfig:
    """Experimental temporal policy; cadence is fixed at 10 ms.

    N consecutive entry-eligible frames open on frame N, spanning (N-1)*10 ms.
    Exit thresholds <= entry thresholds; equality permits zero hysteresis.
    """

    entry: ExcitationConfig
    entry_dwell_frames: int
    exit_speed_threshold_mps: float
    exit_ay_threshold_mps2: float
    cadence_tolerance_s: float

    def __post_init__(self):
        if type(self.entry_dwell_frames) is not int or self.entry_dwell_frames < 1:
            raise ValueError("entry_dwell_frames must be an integer >= 1")
        # Reuse the baseline configuration's numeric validation for exit values.
        self.exit_config()
        if (self.exit_speed_threshold_mps > self.entry.speed_threshold_mps
                or self.exit_ay_threshold_mps2 > self.entry.ay_threshold_mps2):
            raise ValueError("exit thresholds must be <= entry thresholds")
        if (not _finite_number(self.cadence_tolerance_s)
                or not 0 <= self.cadence_tolerance_s < .005):
            raise ValueError("cadence_tolerance_s must be finite in [0, 0.005)")

    def exit_config(self):
        return replace(self.entry, speed_threshold_mps=self.exit_speed_threshold_mps,
                       ay_threshold_mps2=self.exit_ay_threshold_mps2)


@dataclass(frozen=True)
class TemporalExcitationResult:
    frame_id: FrameId
    m3_epoch: int
    t: float
    gate_open: bool
    reason: ExcitationReason
    blocking_input: str | None
    dwell_frames: int
    required_dwell_frames: int
    was_open: bool
    threshold_mode: str
    speed_threshold_mps: float
    ay_threshold_mps2: float
    cycle_step: int | None
    step_s: float | None
    evaluation: ExcitationResult


class TemporalExcitationGate:
    """Bounded state around evaluate_excitation; no additional sensor checks.

    Closed gates qualify at entry thresholds; open gates use exit thresholds.
    Both are strict >: equality at the active threshold closes/clears dwell.
    Any single-frame validation failure closes immediately, even in the band.

    Incoming session/sensor/M3 epoch changes, cycle step != 1, or time step
    outside 0.01 +/- tolerance close and clear dwell. That frame is discarded
    for qualification and becomes the new cadence anchor. Its successor can
    count as qualifying frame 1. An INVALID_FRAME instead clears the anchor;
    the next structurally valid frame starts a new sequence at count 1.
    """

    PERIOD_S = .01

    def __init__(self, config: TemporalExcitationConfig):
        self._config = config
        self._exit = config.exit_config()
        self.reset()

    @property
    def config(self):
        return self._config

    def reset(self):
        """Explicit coordinator reset; next eligible frame starts at count 1."""
        self._identity = self._cycle = self._t = None
        self._open = False
        self._dwell = 0

    def update(self, frame: ExcitationFrame) -> TemporalExcitationResult:
        was_open = self._open
        active = self._exit if was_open else self.config.entry
        evaluation = evaluate_excitation(frame, active)
        cycle_step = step_s = None
        blocking = evaluation.blocking_input
        reason = evaluation.reason
        if reason is ExcitationReason.INVALID_FRAME:
            self.reset()
        else:
            identity = (frame.frame_id.session_id, frame.frame_id.sensor_epoch, frame.m3_epoch)
            discontinuity = None
            if self._identity is not None:
                cycle_step = frame.frame_id.cycle_id - self._cycle
                step_s = frame.t - self._t
                if identity != self._identity:
                    discontinuity = ExcitationReason.IDENTITY_CHANGED
                elif cycle_step != 1:
                    discontinuity = ExcitationReason.CYCLE_DISCONTINUITY
                elif abs(step_s - self.PERIOD_S) > self.config.cadence_tolerance_s:
                    discontinuity = ExcitationReason.TIME_DISCONTINUITY
            # Re-anchor even on a discontinuity or unhealthy measurement frame.
            self._identity, self._cycle, self._t = identity, frame.frame_id.cycle_id, frame.t
            if discontinuity is not None:
                reason, blocking = discontinuity, "frame"
                self._open, self._dwell = False, 0
            elif not evaluation.gate_open:
                self._open, self._dwell = False, 0
            elif not was_open:
                self._dwell += 1
                self._open = self._dwell >= self.config.entry_dwell_frames
                if not self._open:
                    reason, blocking = ExcitationReason.DWELL_PENDING, None
            # While open, retain the completed dwell count (bounded by N).
        return TemporalExcitationResult(
            frame.frame_id, frame.m3_epoch, frame.t, self._open, reason, blocking,
            self._dwell, self.config.entry_dwell_frames, was_open,
            "exit" if was_open else "entry", active.speed_threshold_mps,
            active.ay_threshold_mps2, cycle_step, step_s, evaluation,
        )
