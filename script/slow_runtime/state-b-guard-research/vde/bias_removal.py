"""M2 standstill qualification and initial yaw bias (PRD 0.7 FR-B3, AC-04).

Consumes synchronized ego samples in seconds, m/s and rad/s. Preprocessing
and M3 feedback are outside this module. Acceleration biases stay unresolved.
No thresholds are production calibrations; every configuration is explicit.
"""

from collections import deque
from dataclasses import dataclass
from enum import Enum
from math import fsum, isclose, isfinite
from statistics import median


class WheelProfile(str, Enum):
    """Optional wheels are checked whenever supplied; never silently ignored."""

    REQUIRED_ALL = "required_all"
    OPTIONAL_ALL = "optional_all"


class GateState(str, Enum):
    CLOSED = "closed"
    QUALIFYING = "qualifying"
    OPEN = "open"


class GateReason(str, Enum):
    RESET = "reset"
    QUALIFIED = "qualified"
    YAW_WARMUP = "yaw_warmup"
    ENTRY_DWELL = "entry_dwell"
    ENTRY_SPEED = "entry_speed"
    VEHICLE_MOTION = "vehicle_motion"
    WHEEL_MOTION = "wheel_motion"
    STANDSTILL_FALSE = "standstill_false"
    MISSING = "missing"
    INVALID = "invalid"
    NON_FINITE = "non_finite"
    STALE = "stale"
    FUTURE_SOURCE_TIME = "future_source_time"
    SOURCE_DISCONTINUITY = "source_discontinuity"
    TIME_NON_MONOTONIC = "time_non_monotonic"
    TIME_GAP = "time_gap"
    YAW_UNSTABLE = "yaw_unstable"


@dataclass(frozen=True)
class Signal:
    """One upstream value and its original observation time, not grid time.

    A held observation keeps both its value and source_t unchanged. Upstream
    must decode standstill to bool and supply trustworthy health metadata.
    """

    value: float | bool | None
    valid: bool
    source_t: float | None


@dataclass(frozen=True)
class GateSample:
    """One processing-grid sample; wheels are ordered FL, FR, RL, RR."""

    t: float
    standstill: Signal | None
    v: Signal | None
    r: Signal | None
    wheels: tuple[Signal | None, ...] | None = None


@dataclass(frozen=True)
class StandstillGateConfig:
    """Explicit SI thresholds. See the internal milestone report for policy."""

    wheel_profile: WheelProfile
    vehicle_enter_mps: float
    vehicle_exit_mps: float
    wheel_enter_mps: float
    wheel_exit_mps: float
    entry_dwell_s: float
    max_step_s: float
    standstill_max_age_s: float
    speed_max_age_s: float
    yaw_max_age_s: float
    yaw_window_samples: int
    yaw_min_samples: int
    yaw_min_span_s: float
    yaw_max_range_radps: float
    yaw_max_slope_radps2: float

    def __post_init__(self) -> None:
        if not isinstance(self.wheel_profile, WheelProfile):
            raise ValueError("wheel_profile must be a WheelProfile")
        counts = (self.yaw_window_samples, self.yaw_min_samples)
        if any(type(n) is not int or n < 2 for n in counts):
            raise ValueError("yaw counts must be integers >= 2")
        if self.yaw_min_samples > self.yaw_window_samples:
            raise ValueError("yaw_min_samples exceeds window capacity")
        for name, value in vars(self).items():
            if name == "wheel_profile" or name in ("yaw_window_samples", "yaw_min_samples"):
                continue
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.max_step_s == 0 or self.yaw_min_span_s == 0:
            raise ValueError("max_step_s and yaw_min_span_s must be positive")
        if self.vehicle_enter_mps >= self.vehicle_exit_mps:
            raise ValueError("vehicle entry threshold must be below exit")
        if self.wheel_enter_mps >= self.wheel_exit_mps:
            raise ValueError("wheel entry threshold must be below exit")


@dataclass(frozen=True)
class GateResult:
    """Qualification is permission to collect, not a valid bias estimate.

    reason is the first blocking condition in deterministic check order;
    signal identifies its channel when applicable.
    """

    state: GateState
    qualified: bool
    reason: GateReason
    signal: str | None
    dwell_s: float
    yaw_samples: int
    yaw_span_s: float
    yaw_range_radps: float | None
    yaw_slope_radps2: float | None


def _finite_number(value: object) -> bool:
    try:
        return type(value) in (int, float) and isfinite(value)
    except OverflowError:
        return False


def _above(value: float, limit: float) -> bool:
    # Treat numerical roundoff at exact duration/threshold boundaries as equal.
    return value > limit and not isclose(value, limit, rel_tol=1e-12, abs_tol=1e-12)


def _signal_reason(name: str, signal: Signal | None, t: float, max_age: float,
                   previous: tuple[float, float | bool] | None = None) -> GateReason | None:
    """Shared measurement-health check; no standstill detection or filling."""
    if signal is None or signal.value is None or signal.source_t is None:
        return GateReason.MISSING
    if signal.valid is not True:
        return GateReason.INVALID
    if name == "standstill":
        if type(signal.value) is not bool:
            return GateReason.INVALID
    elif not _finite_number(signal.value):
        return GateReason.NON_FINITE
    if not _finite_number(signal.source_t):
        return GateReason.NON_FINITE
    if signal.source_t > t:
        return GateReason.FUTURE_SOURCE_TIME
    if _above(t - signal.source_t, max_age):
        return GateReason.STALE
    if previous is not None:
        source_t, value = previous
        if signal.source_t < source_t or (signal.source_t == source_t and signal.value != value):
            return GateReason.SOURCE_DISCONTINUITY
    return None


class StandstillGate:
    """Bounded causal gate; O(N) time and O(N) storage for fixed yaw capacity.

    Dwell begins only after yaw count/span qualification. Yaw range and linear
    trend are offset-invariant: a constant nonzero gyro bias is allowed. A
    conservative unstable window closes immediately and is retained to require
    it to flush before recovery. Other failures clear yaw qualification.
    """

    def __init__(self, config: StandstillGateConfig):
        self.config = config
        self._yaw: deque[tuple[float, float]] = deque(maxlen=config.yaw_window_samples)
        self._sources: dict[str, tuple[float, float | bool]] = {}
        self.reset()

    @property
    def result(self) -> GateResult:
        return self._result

    def reset(self) -> GateResult:
        """Start a new clock/sensor session, clearing all retained evidence."""
        self._last_t: float | None = None
        self._entry_t: float | None = None
        self._yaw.clear()
        self._sources.clear()
        self._result = GateResult(GateState.CLOSED, False, GateReason.RESET,
                                  None, 0.0, 0, 0.0, None, None)
        return self._result

    def _close(self, reason: GateReason, signal: str | None = None,
               keep_yaw: bool = False) -> GateResult:
        self._entry_t = None
        if not keep_yaw:
            self._yaw.clear()
        self._result = GateResult(GateState.CLOSED, False, reason, signal, 0.0,
                                  len(self._yaw), self._span(), None, None)
        return self._result

    def _span(self) -> float:
        return self._yaw[-1][0] - self._yaw[0][0] if self._yaw else 0.0

    def _check(self, name: str, signal: Signal | None, t: float,
               max_age: float) -> GateReason | None:
        return _signal_reason(name, signal, t, max_age, self._sources.get(name))

    def update(self, sample: GateSample) -> GateResult:
        """Process current ego evidence only; no interpolation or lookahead."""
        t, cfg = sample.t, self.config
        if not _finite_number(t):
            return self._close(GateReason.NON_FINITE, "t")
        if self._last_t is not None:
            if t <= self._last_t:
                # Preserve the processing-clock high-water mark; explicit reset
                # is necessary for a new time origin.
                return self._close(GateReason.TIME_NON_MONOTONIC, "t")
            if _above(t - self._last_t, cfg.max_step_s):
                self._last_t = t
                self._sources.clear()
                return self._close(GateReason.TIME_GAP, "t")
        self._last_t = t

        channels = [("standstill", sample.standstill, cfg.standstill_max_age_s),
                    ("v", sample.v, cfg.speed_max_age_s),
                    ("r", sample.r, cfg.yaw_max_age_s)]
        if sample.wheels is None:
            if cfg.wheel_profile is WheelProfile.REQUIRED_ALL:
                return self._close(GateReason.MISSING, "wheels")
        else:
            if len(sample.wheels) != 4:
                return self._close(GateReason.INVALID, "wheels")
            channels.extend((name, signal, cfg.speed_max_age_s) for name, signal in
                            zip(("v_fl", "v_fr", "v_rl", "v_rr"), sample.wheels))
        for name, signal, max_age in channels:
            reason = self._check(name, signal, t, max_age)
            if reason is not None:
                return self._close(reason, name)
        # All channels have passed completeness, type, health and time checks.
        for name, signal, _ in channels:
            self._sources[name] = (signal.source_t, signal.value)

        if sample.standstill.value is not True:
            return self._close(GateReason.STANDSTILL_FALSE, "standstill")
        if _above(abs(sample.v.value), cfg.vehicle_exit_mps):
            return self._close(GateReason.VEHICLE_MOTION, "v")
        if sample.wheels is not None:
            for name, signal in zip(("v_fl", "v_fr", "v_rl", "v_rr"), sample.wheels):
                if _above(abs(signal.value), cfg.wheel_exit_mps):
                    return self._close(GateReason.WHEEL_MOTION, name)

        was_open = self._result.qualified
        if not was_open:
            if _above(abs(sample.v.value), cfg.vehicle_enter_mps):
                return self._close(GateReason.ENTRY_SPEED, "v")
            if sample.wheels is not None:
                for name, signal in zip(("v_fl", "v_fr", "v_rl", "v_rr"), sample.wheels):
                    if _above(abs(signal.value), cfg.wheel_enter_mps):
                        return self._close(GateReason.ENTRY_SPEED, name)

        source_t, yaw = sample.r.source_t, sample.r.value
        if not self._yaw or source_t > self._yaw[-1][0]:
            self._yaw.append((source_t, yaw))
        span = self._span()
        if len(self._yaw) < cfg.yaw_min_samples or _above(cfg.yaw_min_span_s, span):
            self._entry_t = None
            self._result = GateResult(GateState.QUALIFYING, False, GateReason.YAW_WARMUP,
                                      "r", 0.0, len(self._yaw), span, None, None)
            return self._result

        values = [r for _, r in self._yaw]
        yaw_range = max(values) - min(values)
        if not isfinite(yaw_range):
            return self._close(GateReason.NON_FINITE, "r")
        # Center relative times and values to avoid dependence on clock origin
        # and on a constant (possibly nonzero) gyro bias.
        origin_t, origin_r = self._yaw[0]
        times = [ts - origin_t for ts, _ in self._yaw]
        offsets = [r - origin_r for r in values]
        mean_t, mean_r = sum(times) / len(times), sum(offsets) / len(offsets)
        try:
            denominator = sum((ts - mean_t) ** 2 for ts in times)
            if not isfinite(denominator) or denominator <= 0:
                return self._close(GateReason.NON_FINITE, "r")
            slope = sum((ts - mean_t) * (r - mean_r) for ts, r in zip(times, offsets)) / denominator
        except OverflowError:
            return self._close(GateReason.NON_FINITE, "r")
        if not isfinite(slope):
            return self._close(GateReason.NON_FINITE, "r")
        if (_above(yaw_range, cfg.yaw_max_range_radps)
                or _above(abs(slope), cfg.yaw_max_slope_radps2)):
            self._close(GateReason.YAW_UNSTABLE, "r", keep_yaw=True)
            self._result = GateResult(GateState.CLOSED, False, GateReason.YAW_UNSTABLE,
                                      "r", 0.0, len(self._yaw), span, yaw_range, slope)
            return self._result

        if self._entry_t is None:
            self._entry_t = t
        dwell = t - self._entry_t
        qualified = was_open or not _above(cfg.entry_dwell_s, dwell)
        self._result = GateResult(GateState.OPEN if qualified else GateState.QUALIFYING,
                                  qualified, GateReason.QUALIFIED if qualified else GateReason.ENTRY_DWELL,
                                  None, dwell, len(self._yaw), span, yaw_range, slope)
        return self._result


class BiasState(str, Enum):
    UNINITIALIZED = "uninitialized"
    COLLECTING = "collecting"
    VALID = "valid"
    HOLD = "hold"
    DEGRADED = "degraded"


class BiasReason(str, Enum):
    RESET = "reset"
    WAIT_GATE = "wait_gate"
    WAIT_SOURCE = "wait_source"
    INSUFFICIENT_SAMPLES = "insufficient_samples"
    INSUFFICIENT_SPAN = "insufficient_span"
    INLIER_COUNT = "inlier_count"
    INLIER_RATIO = "inlier_ratio"
    INLIER_SPAN = "inlier_span"
    SCALE = "scale"
    TEMPORAL_COVERAGE = "temporal_coverage"
    UNSTABLE = "unstable"
    NUMERIC = "numeric"
    GATE_REJECTED = "gate_rejected"
    MEASUREMENT_INVALID = "measurement_invalid"
    ACCEPTED = "accepted"
    LOCKED = "locked"
    HELD = "held"


@dataclass(frozen=True)
class YawBiasConfig:
    """All thresholds explicit; quantities are seconds, rad/s or ratios.

    mad_scale_factor converts MAD to a chosen scale (e.g. normal-consistent
    scale in a test fixture). It does not calibrate confidence. Acceleration
    max age controls pass-through health only, never calibration.
    """

    gate: StandstillGateConfig
    window_samples: int
    min_samples: int
    min_span_s: float
    min_inliers: int
    min_inlier_ratio: float
    min_inlier_span_s: float
    mad_scale_factor: float
    inlier_sigma_multiplier: float
    inlier_floor_radps: float
    max_robust_scale_radps: float
    min_half_inliers: int
    max_half_shift_radps: float
    accel_max_age_s: float

    def __post_init__(self) -> None:
        if not isinstance(self.gate, StandstillGateConfig):
            raise ValueError("gate must be a StandstillGateConfig")
        for name in ("window_samples", "min_samples", "min_inliers", "min_half_inliers"):
            value = getattr(self, name)
            if type(value) is not int or value < 2:
                raise ValueError(f"{name} must be an integer >= 2")
        if not 2 <= self.min_inliers <= self.min_samples <= self.window_samples:
            raise ValueError("require min_inliers <= min_samples <= window_samples")
        if 2 * self.min_half_inliers > self.min_inliers:
            raise ValueError("min_inliers must support both temporal halves")
        for name, value in vars(self).items():
            if name in ("gate", "window_samples", "min_samples", "min_inliers", "min_half_inliers"):
                continue
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        for name in ("min_span_s", "min_inlier_span_s", "mad_scale_factor", "inlier_sigma_multiplier"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} must be positive")
        if not 0 < self.min_inlier_ratio <= 1:
            raise ValueError("min_inlier_ratio must be in (0, 1]")
        if self.min_inlier_span_s > self.min_span_s:
            raise ValueError("inlier span must not exceed minimum window span")


@dataclass(frozen=True)
class CalibrationDiagnostics:
    """Heuristic window quality, never a confidence probability or variance."""

    samples: int = 0
    inliers: int = 0
    inlier_ratio: float | None = None
    mad_radps: float | None = None
    robust_scale_radps: float | None = None
    cutoff_radps: float | None = None
    span_s: float = 0.0
    inlier_span_s: float = 0.0
    half_shift_radps: float | None = None
    candidate_radps: float | None = None


@dataclass(frozen=True)
class BiasResult:
    state: BiasState
    reason: BiasReason
    gate: GateResult
    bias_r: float | None
    valid_yaw_bias: bool
    valid_r_sample: bool
    r_sample_reason: GateReason | None
    applied_bias_r: float | None
    r_corrected: float | None
    yaw_bias_applied: bool
    ax_corrected: float | None
    ay_corrected: float | None
    valid_ax_sample: bool
    valid_ay_sample: bool
    ax_sample_reason: GateReason | None
    ay_sample_reason: GateReason | None
    bias_ax: float | None
    bias_ay: float | None
    valid_ax_bias: bool
    valid_ay_bias: bool
    diagnostics: CalibrationDiagnostics
    session_id: int
    reset_reason: str
    accepted_t: float | None


_NORMAL_GATE_REASONS = frozenset({
    GateReason.RESET, GateReason.YAW_WARMUP, GateReason.ENTRY_DWELL,
    GateReason.ENTRY_SPEED, GateReason.VEHICLE_MOTION, GateReason.WHEEL_MOTION,
    GateReason.STANDSTILL_FALSE,
})


class YawBiasInitializer:
    """Causal locked initial yaw bias using exactly one StandstillGate.

    The calibration window starts at gate qualification. Only original yaw
    observations at/after that processing boundary are eligible. Robust
    statistics use no reference data and cannot establish physical standstill.
    O(N log N + G) work and O(N + G) memory for configured window sizes.
    """

    def __init__(self, config: YawBiasConfig):
        self.config = config
        self._gate = StandstillGate(config.gate)
        self._window: deque[tuple[float, float]] = deque(maxlen=config.window_samples)
        self._health_sources: dict[str, tuple[float, float | bool]] = {}
        self._session_id = -1
        self.reset("startup")

    def reset(self, reason: str = "explicit") -> None:
        """Explicit new session: clears accepted bias and all prior evidence."""
        self._session_id += 1
        self._reset_reason = reason
        self._gate.reset()
        self._window.clear()
        self._health_sources.clear()
        self._qualification_t: float | None = None
        self._last_collected_source: float | None = None
        self._bias: float | None = None
        self._accepted_t: float | None = None
        self._diagnostics = CalibrationDiagnostics()
        self._state = BiasState.UNINITIALIZED

    def _health(self, name: str, signal: Signal | None, t: float,
                max_age: float, clock_fault: bool) -> GateReason | None:
        if clock_fault:
            return self._gate.result.reason
        reason = _signal_reason(name, signal, t, max_age, self._health_sources.get(name))
        if reason is None:
            self._health_sources[name] = (signal.source_t, signal.value)
        return reason

    def _candidate(self) -> BiasReason | None:
        """Compute diagnostics on the current window; None means acceptable."""
        cfg, points = self.config, list(self._window)
        n = len(points)
        span = points[-1][0] - points[0][0] if points else 0.0
        self._diagnostics = CalibrationDiagnostics(samples=n, span_s=span)
        if n < cfg.min_samples:
            return BiasReason.INSUFFICIENT_SAMPLES
        if _above(cfg.min_span_s, span):
            return BiasReason.INSUFFICIENT_SPAN
        try:
            values = [r for _, r in points]
            center = median(values)
            deviations = [abs(r - center) for r in values]
            mad = median(deviations)
            scale = cfg.mad_scale_factor * mad
            cutoff = max(cfg.inlier_sigma_multiplier * scale, cfg.inlier_floor_radps)
            if not all(isfinite(x) for x in (center, mad, scale, cutoff, *deviations)):
                return BiasReason.NUMERIC
            inliers = [(t, r) for (t, r), d in zip(points, deviations) if not _above(d, cutoff)]
            count = len(inliers)
            ratio = count / n
            inlier_span = inliers[-1][0] - inliers[0][0] if inliers else 0.0
            # Mean of MAD-selected inliers retains Gaussian efficiency while
            # limiting the effect of observations beyond the declared cutoff.
            candidate = fsum(r / count for _, r in inliers) if count else None
            midpoint = points[0][0] + span / 2
            left = [r for t, r in inliers if t <= midpoint]
            right = [r for t, r in inliers if t > midpoint]
            shift = abs(median(left) - median(right)) if left and right else None
            if candidate is not None and not isfinite(candidate):
                return BiasReason.NUMERIC
            if shift is not None and not isfinite(shift):
                return BiasReason.NUMERIC
        except (OverflowError, ValueError):
            return BiasReason.NUMERIC
        self._diagnostics = CalibrationDiagnostics(n, count, ratio, mad, scale, cutoff,
                                                  span, inlier_span, shift, candidate)
        if count < cfg.min_inliers:
            return BiasReason.INLIER_COUNT
        if _above(cfg.min_inlier_ratio, ratio):
            return BiasReason.INLIER_RATIO
        if _above(cfg.min_inlier_span_s, inlier_span):
            return BiasReason.INLIER_SPAN
        if _above(scale, cfg.max_robust_scale_radps):
            return BiasReason.SCALE
        if min(len(left), len(right)) < cfg.min_half_inliers:
            return BiasReason.TEMPORAL_COVERAGE
        if _above(shift, cfg.max_half_shift_radps):
            return BiasReason.UNSTABLE
        return None

    def update(self, sample: GateSample, *, ax: Signal | None = None,
               ay: Signal | None = None) -> BiasResult:
        """Update from raw ego data. ax/ay are healthy pass-through only.

        Clock faults suppress all current corrected measurements, but never
        silently discard an accepted session bias. Explicit reset clears it.
        Bias validity and current measurement health are independent.
        """
        gate = self._gate.update(sample)
        clock_fault = (gate.reason in (GateReason.TIME_NON_MONOTONIC, GateReason.TIME_GAP)
                       or (gate.reason is GateReason.NON_FINITE and gate.signal == "t"))
        if gate.reason is GateReason.TIME_GAP:
            self._health_sources.clear()
        r_reason = self._health("r", sample.r, sample.t, self.config.gate.yaw_max_age_s, clock_fault)
        ax_reason = self._health("ax", ax, sample.t, self.config.accel_max_age_s, clock_fault)
        ay_reason = self._health("ay", ay, sample.t, self.config.accel_max_age_s, clock_fault)

        if not gate.qualified or r_reason is not None:
            self._window.clear()
            self._qualification_t = None
            self._last_collected_source = None
            if self._bias is None:
                self._diagnostics = CalibrationDiagnostics()
            degraded = r_reason is not None or gate.reason not in _NORMAL_GATE_REASONS
            self._state = (BiasState.DEGRADED if degraded else
                           BiasState.HOLD if self._bias is not None else BiasState.UNINITIALIZED)
            reason = (BiasReason.MEASUREMENT_INVALID if r_reason is not None else
                      BiasReason.GATE_REJECTED if degraded else
                      BiasReason.HELD if self._bias is not None else BiasReason.WAIT_GATE)
        elif self._bias is not None:
            self._state, reason = BiasState.VALID, BiasReason.LOCKED
        else:
            if self._qualification_t is None:
                self._qualification_t = sample.t
            source_t, yaw = sample.r.source_t, sample.r.value
            distinct = self._last_collected_source is None or source_t > self._last_collected_source
            if source_t >= self._qualification_t and distinct:
                self._window.append((source_t, yaw))
                self._last_collected_source = source_t
                reason = self._candidate()
            else:
                reason = BiasReason.WAIT_SOURCE
            if reason is None:
                self._bias = self._diagnostics.candidate_radps
                self._accepted_t = sample.t
                self._window.clear()
                self._state, reason = BiasState.VALID, BiasReason.ACCEPTED
            elif reason in (BiasReason.INSUFFICIENT_SAMPLES, BiasReason.INSUFFICIENT_SPAN,
                            BiasReason.WAIT_SOURCE):
                self._state = BiasState.COLLECTING
            else:
                self._state = BiasState.DEGRADED

        healthy_r = r_reason is None
        applied = (self._bias if self._bias is not None else 0.0) if healthy_r else None
        corrected = sample.r.value - applied if healthy_r else None
        if corrected is not None and not isfinite(corrected):
            healthy_r, r_reason = False, GateReason.NON_FINITE
            applied, corrected = None, None
            self._state, reason = BiasState.DEGRADED, BiasReason.MEASUREMENT_INVALID
        return BiasResult(
            self._state, reason, gate, self._bias, self._bias is not None,
            healthy_r, r_reason, applied, corrected, healthy_r and self._bias is not None,
            ax.value if ax_reason is None else None, ay.value if ay_reason is None else None,
            ax_reason is None, ay_reason is None, ax_reason, ay_reason,
            None, None, False, False, self._diagnostics, self._session_id,
            self._reset_reason, self._accepted_t,
        )
