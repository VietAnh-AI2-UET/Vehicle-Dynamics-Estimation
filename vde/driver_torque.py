"""Standalone M9-A, FR-E3/FR-E4: declared torque balance and hands-on.

No motor/column conversion, tyre model, log reader or reference input lives
here. Upstream must verify each declaration; naming a raw signal T_EPS is
not a verified mapping. All configuration values are experiment choices.
Override remains unknown because PRD 0.7 specifies no policy or thresholds.
"""

from dataclasses import dataclass, fields
from enum import Enum

from .bias_removal import Signal, _finite_number


TORQUE_UNIT = "Nm"
POSITIVE_DIRECTION = "handwheel_left"
TORQUE_REFERENCE = "handwheel_column"
BALANCE_EQUATION = "T_sens=T_driver+T_EPS+T_aligning"
_CHANNELS = ("T_sens", "T_EPS", "T_aligning")


@dataclass(frozen=True)
class TorqueDeclaration:
    """Upstream assertion about the ALREADY mapped component, not raw data.

    Positive torque tends to steer left (CCW viewed by the driver looking
    toward the front along the column). All terms are equivalent Nm at the
    handwheel column. EPS/aligning are signed contributions in the stated
    balance, not unsigned magnitudes. T_sens must support that balance.
    mapping_id names the upstream evidence/version verifying these facts.
    clock_id identifies a shared seconds clock AND run/epoch.
    """

    unit: str
    positive_direction: str
    reference_point: str
    balance_equation: str
    clock_id: str
    mapping_id: str


@dataclass(frozen=True)
class TorqueInput:
    """Preserve original source_t on holds; available_t is first availability.

    For a modelled term, source_t is the effective physical time represented
    by the estimate, not its computation time. Upstream validity includes
    model health and causal use of its dependencies. No future interpolation.
    """

    signal: Signal | None
    declaration: TorqueDeclaration | None
    available_t: float | None


@dataclass(frozen=True)
class TorqueFrame:
    t: float
    clock_id: str
    T_sens: TorqueInput | None
    T_EPS: TorqueInput | None
    T_aligning: TorqueInput | None


@dataclass(frozen=True)
class DriverTorqueConfig:
    # Required choices: no implicit production torque/timing calibration.
    entry_threshold_nm: float
    exit_threshold_nm: float
    max_age_s: float
    max_skew_s: float
    max_step_s: float

    def __post_init__(self):
        for field in fields(self):
            value = getattr(self, field.name)
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{field.name} must be finite and nonnegative")
        if self.entry_threshold_nm <= self.exit_threshold_nm:
            raise ValueError("entry_threshold_nm must exceed exit_threshold_nm")
        if self.max_step_s <= 0:
            raise ValueError("max_step_s must be positive")


class HandsOnState(str, Enum):
    UNKNOWN = "unknown"
    HANDS_OFF = "hands_off"
    HANDS_ON = "hands_on"


class TorqueReason(str, Enum):
    VALID = "valid"
    INVALID_FRAME = "invalid_frame"
    TIME_NON_MONOTONIC = "time_non_monotonic"
    MISSING_INPUT = "missing_input"
    INVALID_INPUT = "invalid_input"
    NON_FINITE = "non_finite"
    UNDECLARED_INPUT = "undeclared_input"
    INCOMPATIBLE_INPUT = "incompatible_input"
    FUTURE_SAMPLE = "future_sample"
    NOT_AVAILABLE = "not_available"
    INVALID_TIMING = "invalid_timing"
    STALE_INPUT = "stale_input"
    EXCESSIVE_SKEW = "excessive_skew"
    NON_FINITE_RESULT = "non_finite_result"


@dataclass(frozen=True)
class DriverTorqueResult:
    t: float
    driver_torque_nm: float | None
    valid: bool
    hands_on_state: HandsOnState
    reason: TorqueReason
    blocking_input: str | None
    history_reset: bool
    # None always: an unknown override decision, even with confirmed hands-on.
    override: bool | None = None

    @property
    def hands_on(self) -> bool | None:
        if self.hands_on_state is HandsOnState.UNKNOWN:
            return None
        return self.hands_on_state is HandsOnState.HANDS_ON


def _nonblank(value):
    return isinstance(value, str) and bool(value.strip())


class DriverTorqueEstimator:
    """One causal frame per call, bounded state, no dwell/filtering.

    |T_driver| >= entry -> ON; <= exit -> OFF; strictly between -> retain
    prior state. Startup/reset in the band remains UNKNOWN (torque may still
    be valid). Invalid input clears history immediately, never emits zero.
    Clock/mapping changes and gaps > max_step_s clear hysteresis history;
    a healthy current frame may then classify at either outer boundary.
    Duplicate/backward frame times are invalid until time advances or reset.
    """

    def __init__(self, config: DriverTorqueConfig):
        self.config = config
        self.reset()

    def reset(self) -> None:
        self._state = HandsOnState.UNKNOWN
        self._last_t = None
        self._clock_id = None
        self._declarations = None

    def step(self, frame: TorqueFrame) -> DriverTorqueResult:
        config = self.config
        history_reset = self._last_t is None

        def reject(reason, blocking):
            self._state = HandsOnState.UNKNOWN
            self._declarations = None
            return DriverTorqueResult(frame.t, None, False, self._state,
                                      reason, blocking, True)

        if not _finite_number(frame.t) or not _nonblank(frame.clock_id):
            return reject(TorqueReason.INVALID_FRAME, "frame")
        if frame.clock_id != self._clock_id:
            self.reset()
            self._clock_id = frame.clock_id
            history_reset = True
        if self._last_t is not None:
            if frame.t <= self._last_t:
                return reject(TorqueReason.TIME_NON_MONOTONIC, "frame")
            if frame.t - self._last_t > config.max_step_s:
                self._state = HandsOnState.UNKNOWN
                history_reset = True
        self._last_t = frame.t

        values, times, declarations = [], [], []
        for name in _CHANNELS:
            item = getattr(frame, name)
            if item is None:
                return reject(TorqueReason.MISSING_INPUT, name)
            if not isinstance(item, TorqueInput):
                return reject(TorqueReason.INVALID_INPUT, name)
            signal = item.signal
            if signal is None:
                return reject(TorqueReason.MISSING_INPUT, name)
            if not isinstance(signal, Signal):
                return reject(TorqueReason.INVALID_INPUT, name)
            if signal.value is None or signal.source_t is None:
                return reject(TorqueReason.MISSING_INPUT, name)
            if signal.valid is not True:
                return reject(TorqueReason.INVALID_INPUT, name)
            if not _finite_number(signal.value) or not _finite_number(signal.source_t):
                return reject(TorqueReason.NON_FINITE, name)
            declaration = item.declaration
            if (not isinstance(declaration, TorqueDeclaration)
                    or not all(_nonblank(getattr(declaration, field.name))
                               for field in fields(TorqueDeclaration))):
                return reject(TorqueReason.UNDECLARED_INPUT, name)
            if (declaration.unit != TORQUE_UNIT
                    or declaration.positive_direction != POSITIVE_DIRECTION
                    or declaration.reference_point != TORQUE_REFERENCE
                    or declaration.balance_equation != BALANCE_EQUATION
                    or declaration.clock_id != frame.clock_id):
                return reject(TorqueReason.INCOMPATIBLE_INPUT, name)
            if item.available_t is None:
                return reject(TorqueReason.MISSING_INPUT, name)
            if not _finite_number(item.available_t):
                return reject(TorqueReason.NON_FINITE, name)
            if signal.source_t > frame.t:
                return reject(TorqueReason.FUTURE_SAMPLE, name)
            if item.available_t > frame.t:
                return reject(TorqueReason.NOT_AVAILABLE, name)
            if item.available_t < signal.source_t:
                return reject(TorqueReason.INVALID_TIMING, name)
            if frame.t - signal.source_t > config.max_age_s:
                return reject(TorqueReason.STALE_INPUT, name)
            values.append(signal.value)
            times.append(signal.source_t)
            declarations.append(declaration)
        if max(times) - min(times) > config.max_skew_s:
            return reject(TorqueReason.EXCESSIVE_SKEW, "components")

        torque = values[0] - values[1] - values[2]
        if not _finite_number(torque):
            return reject(TorqueReason.NON_FINITE_RESULT, "balance")
        if tuple(declarations) != self._declarations:
            self._state = HandsOnState.UNKNOWN
            history_reset = True
        self._declarations = tuple(declarations)
        if abs(torque) >= config.entry_threshold_nm:
            self._state = HandsOnState.HANDS_ON
        elif abs(torque) <= config.exit_threshold_nm:
            self._state = HandsOnState.HANDS_OFF
        return DriverTorqueResult(frame.t, torque, True, self._state,
                                  TorqueReason.VALID, None, history_reset)
