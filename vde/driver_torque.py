"""M9, FR-E3/FR-E4: declared steering balances and hands-on.

No motor/column conversion, tyre model, log reader or reference input lives
here. Upstream must verify each declaration; naming a raw signal T_EPS is
not a verified mapping. All configuration values are experiment choices.
The independent torque estimator leaves override unknown. M10 replay can qualify
it downstream using the applied LKA overlay and the provisional detector.
"""

from collections import deque
from dataclasses import dataclass, fields
from enum import Enum
from math import expm1, isclose, pi

from .bias_removal import Signal, _finite_number


TORQUE_UNIT = "Nm"
POSITIVE_DIRECTION = "handwheel_left"
TORQUE_REFERENCE = "handwheel_column"
BALANCE_EQUATION = "T_sens=T_driver+T_EPS+T_aligning"
_CHANNELS = ("T_sens", "T_EPS", "T_aligning")
HANDWHEEL_REFERENCE = "handwheel_above_torsion_bar"
HANDWHEEL_BALANCE = "T_driver=T_sens+J_sw*alpha+B_sw*omega_f+T_fric_sw*sign(omega_f)"
HANDWHEEL_CHANNELS = (("T_sens", "Nm"), ("theta_sw", "rad"), ("omega_sw", "rad/s"))
HANDWHEEL_PERIOD_S = .01
_TIME_TOLERANCE_S = 1e-9
# At 100 Hz, keep half a second to compare a steady torque level with
# three recent 50 ms means. The limits are from simulator replay.
_RELEASE_HISTORY_FRAMES = 50
_RELEASE_BASELINE_FRAMES = 18
_RELEASE_BLOCK_FRAMES = 5


@dataclass(frozen=True)
class TorqueDeclaration:
    """Upstream assertion about a component already mapped to a steering balance.

    Positive torque tends to steer left (CCW viewed by the driver looking
    toward the front along the column). Angles and speeds use the same sign.
    EPS/aligning in the legacy balance are signed contributions. In the wheel
    model T_sens is the torque transmitted from the wheel to the torsion bar.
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
class HandwheelFrame:
    """Synchronous 100 Hz torsion torque, handwheel angle and handwheel speed."""

    t: float
    clock_id: str
    T_sens: TorqueInput | None
    theta_sw: TorqueInput | None
    omega_sw: TorqueInput | None


@dataclass(frozen=True)
class HandwheelCalibration:
    inertia_kg_m2: float
    damping_nm_s_per_rad: float
    friction_nm: float
    source: str

    def __post_init__(self):
        for name in ("inertia_kg_m2", "damping_nm_s_per_rad", "friction_nm"):
            value = getattr(self, name)
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.inertia_kg_m2 <= 0 or not _nonblank(self.source):
            raise ValueError("positive handwheel inertia and calibration source required")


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
    DRIVER_ACTOR_UNQUALIFIED = "driver_actor_unqualified"
    WARMING_UP = "warming_up"


@dataclass(frozen=True)
class DriverTorqueResult:
    t: float
    driver_torque_nm: float | None
    valid: bool
    hands_on_state: HandsOnState
    reason: TorqueReason
    blocking_input: str | None
    history_reset: bool
    # None until a separate intervention detector has qualified the LKA overlay.
    override: bool | None = None

    @property
    def hands_on(self) -> bool | None:
        if self.hands_on_state is HandsOnState.UNKNOWN:
            return None
        return self.hands_on_state is HandsOnState.HANDS_ON


def _nonblank(value):
    return isinstance(value, str) and bool(value.strip())


def _component_reason(item, t, clock_id, unit, reference, balance, max_age_s):
    if item is None:
        return TorqueReason.MISSING_INPUT
    if not isinstance(item, TorqueInput):
        return TorqueReason.INVALID_INPUT
    signal = item.signal
    if signal is None:
        return TorqueReason.MISSING_INPUT
    if not isinstance(signal, Signal):
        return TorqueReason.INVALID_INPUT
    if signal.value is None or signal.source_t is None:
        return TorqueReason.MISSING_INPUT
    if signal.valid is not True:
        return TorqueReason.INVALID_INPUT
    if not _finite_number(signal.value) or not _finite_number(signal.source_t):
        return TorqueReason.NON_FINITE
    declaration = item.declaration
    if (not isinstance(declaration, TorqueDeclaration)
            or not all(_nonblank(getattr(declaration, field.name)) for field in fields(TorqueDeclaration))):
        return TorqueReason.UNDECLARED_INPUT
    if (declaration.unit != unit or declaration.positive_direction != POSITIVE_DIRECTION
            or declaration.reference_point != reference or declaration.balance_equation != balance
            or declaration.clock_id != clock_id):
        return TorqueReason.INCOMPATIBLE_INPUT
    if item.available_t is None:
        return TorqueReason.MISSING_INPUT
    if not _finite_number(item.available_t):
        return TorqueReason.NON_FINITE
    if signal.source_t > t:
        return TorqueReason.FUTURE_SAMPLE
    if item.available_t > t:
        return TorqueReason.NOT_AVAILABLE
    if item.available_t < signal.source_t:
        return TorqueReason.INVALID_TIMING
    if t - signal.source_t > max_age_s:
        return TorqueReason.STALE_INPUT
    return None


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
            reason = _component_reason(item, frame.t, frame.clock_id, TORQUE_UNIT,
                                       TORQUE_REFERENCE, BALANCE_EQUATION, config.max_age_s)
            if reason is not None:
                return reject(reason, name)
            values.append(item.signal.value)
            times.append(item.signal.source_t)
            declarations.append(item.declaration)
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


def _sign(value):
    return int(value > 0) - int(value < 0)


class HandwheelTorqueEstimator:
    """Causal wheel balance and signed torque dwell on consecutive 100 Hz sources."""

    def __init__(self, calibration: HandwheelCalibration, *, driver_actor: str,
                 entry_threshold_nm: float = .5, exit_threshold_nm: float = .25,
                 speed_cutoff_hz: float = 30., torque_cutoff_hz: float = 10.,
                 entry_dwell_s: float = .15):
        for value in (speed_cutoff_hz, torque_cutoff_hz, entry_dwell_s):
            if not _finite_number(value) or value <= 0:
                raise ValueError("handwheel filter cutoffs and dwell must be positive")
        if (not _finite_number(entry_threshold_nm) or not _finite_number(exit_threshold_nm)
                or not 0 <= exit_threshold_nm < entry_threshold_nm):
            raise ValueError("hands-on entry threshold must exceed the nonnegative exit threshold")
        self.calibration = calibration
        self.driver_actor = driver_actor
        self.entry_threshold_nm = entry_threshold_nm
        self.exit_threshold_nm = exit_threshold_nm
        self.speed_cutoff_hz = speed_cutoff_hz
        self.torque_cutoff_hz = torque_cutoff_hz
        self.entry_dwell_s = entry_dwell_s
        self._clock_id = self._last_t = None
        self._clear_history()

    def _clear_history(self):
        self._omega_f = self._omega_t = self._torque_f = self._declarations = None
        self._state = HandsOnState.UNKNOWN
        self._entry_start = None
        self._entry_sign = 0
        self._release_history = deque(maxlen=_RELEASE_HISTORY_FRAMES)

    def _released_after_torque_decay(self, torque, direction):
        """Recognize a sustained unloading trend in the simulator.

        A steady low contribution and a sign change do not qualify. The
        normal exit threshold still governs other torque histories.
        """
        if self.driver_actor != "simulated_driver" or self._state is not HandsOnState.HANDS_ON:
            return False
        entry, exit = self.entry_threshold_nm, self.exit_threshold_nm
        near_exit = exit + .6 * (entry - exit)
        if (exit == 0. or len(self._release_history) < _RELEASE_HISTORY_FRAMES
                or abs(torque) > near_exit or abs(self._torque_f) > entry):
            return False
        magnitudes = [direction * sample for sample in self._release_history]
        if min(magnitudes) <= 0.:
            return False
        baseline = magnitudes[:_RELEASE_BASELINE_FRAMES]
        level = sum(baseline) / len(baseline)
        if level < 2 * entry or max(baseline) - min(baseline) > .12 * level:
            return False
        recent = magnitudes[-3 * _RELEASE_BLOCK_FRAMES:]
        first, middle, last = (
            sum(recent[i:i + _RELEASE_BLOCK_FRAMES]) / _RELEASE_BLOCK_FRAMES
            for i in range(0, len(recent), _RELEASE_BLOCK_FRAMES)
        )
        return (last <= min(near_exit, .4 * level)
                and .60 * first <= middle <= .92 * first
                and .60 * middle <= last <= .92 * middle)

    def _classify(self, torque, dt, t):
        self._release_history.append(torque)
        if self._torque_f is None:
            self._torque_f = torque
        else:
            weight = -expm1(-2 * pi * self.torque_cutoff_hz * dt)
            self._torque_f = (1 - weight) * self._torque_f + weight * torque

        # Dwell requires sustained torque in one direction. A filtered tail of
        # a short pulse or a sign reversal cannot extend the entry candidate.
        direction = _sign(torque)
        above_entry = (abs(torque) >= self.entry_threshold_nm
                       and direction * self._torque_f >= self.entry_threshold_nm)
        if above_entry:
            if self._entry_start is None or direction != self._entry_sign:
                self._entry_start, self._entry_sign = t, direction
            if t - self._entry_start >= self.entry_dwell_s - _TIME_TOLERANCE_S:
                self._state = HandsOnState.HANDS_ON
        else:
            self._entry_start = None
            if abs(self._torque_f) <= self.exit_threshold_nm or self._released_after_torque_decay(torque, direction):
                self._state = HandsOnState.HANDS_OFF

    def step(self, frame: HandwheelFrame) -> DriverTorqueResult:
        def reject(reason, blocking):
            self._clear_history()
            return DriverTorqueResult(frame.t, None, False, self._state, reason, blocking, True)

        if self.driver_actor not in ("human", "simulated_driver"):
            return reject(TorqueReason.DRIVER_ACTOR_UNQUALIFIED, "driver_actor")
        if not _finite_number(frame.t) or not _nonblank(frame.clock_id):
            return reject(TorqueReason.INVALID_FRAME, "frame")
        if frame.clock_id != self._clock_id:
            self._clock_id, self._last_t = frame.clock_id, None
            self._clear_history()
        if self._last_t is not None and frame.t <= self._last_t:
            return reject(TorqueReason.TIME_NON_MONOTONIC, "frame")
        self._last_t = frame.t

        declarations = []
        for name, unit in HANDWHEEL_CHANNELS:
            item = getattr(frame, name)
            reason = _component_reason(item, frame.t, frame.clock_id, unit, HANDWHEEL_REFERENCE,
                                       HANDWHEEL_BALANCE, _TIME_TOLERANCE_S)
            if reason is not None:
                return reject(reason, name)
            declarations.append(item.declaration)

        omega = frame.omega_sw.signal.value
        omega_t = frame.omega_sw.signal.source_t
        dt = omega_t - self._omega_t if self._omega_t is not None else 0.
        declarations = tuple(declarations)
        if (declarations != self._declarations
                or not isclose(dt, HANDWHEEL_PERIOD_S, rel_tol=0., abs_tol=_TIME_TOLERANCE_S)):
            self._clear_history()
            self._omega_f, self._omega_t, self._declarations = omega, omega_t, declarations
            return DriverTorqueResult(frame.t, None, False, self._state, TorqueReason.WARMING_UP, "omega_sw", True)

        omega_f = self._omega_f + -expm1(-2 * pi * self.speed_cutoff_hz * dt) * (omega - self._omega_f)
        alpha = (omega_f - self._omega_f) / dt
        p = self.calibration
        torque = (frame.T_sens.signal.value + p.inertia_kg_m2 * alpha
                  + p.damping_nm_s_per_rad * omega_f + p.friction_nm * _sign(omega_f))
        if not _finite_number(torque):
            return reject(TorqueReason.NON_FINITE_RESULT, "balance")
        self._omega_f, self._omega_t = omega_f, omega_t
        self._classify(torque, dt, frame.t)
        return DriverTorqueResult(frame.t, torque, True, self._state, TorqueReason.VALID, None, False)
