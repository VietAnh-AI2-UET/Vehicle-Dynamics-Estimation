"""M2–M3 total-bias feedback protocol (PRD 0.7 §4.2).

All values are SI; biases are TOTAL relative to raw ego measurements. The
unchanged initializer runs on raw input. Only the outer correction frame is
the integration output. No EKF is implemented. An explicit lifecycle policy
enables bounded HOLD, expiry, delayed feedback, resets and seed handoff. With
no lifecycle policy, the original fail-closed 5B.1 single-cycle API is preserved.

Serial API: process C[k], then stage feedback F[k], then process C[k+1].
Delayed receipts are supported in lifecycle mode; callers serialize all API
calls around the process latch. This module does not implement a scheduler.
"""

from dataclasses import dataclass, replace
from collections import OrderedDict
from enum import Enum

from .bias_removal import (BiasResult, GateSample, Signal, YawBiasConfig, YawBiasInitializer,
                           _finite_number, _signal_reason)


class FeedbackSchema(str, Enum):
    TOTAL_RAW_SI_V1 = "M2_M3_TOTAL_RAW_SI_V1"


class CorrectionSchema(str, Enum):
    WITH_OFFSET_SI_V1 = "M2_CORRECTED_WITH_OFFSET_SI_V1"


class UncertaintyKind(str, Enum):
    MODEL_PRIOR = "model_prior"
    FILTER_COVARIANCE = "filter_covariance"
    UNKNOWN = "unknown"


class FeedbackAction(str, Enum):
    ESTIMATE = "estimate"
    NO_UPDATE = "no_update"
    REVOKE = "revoke"


class CorrectionMode(str, Enum):
    PASSTHROUGH = "passthrough"
    INITIAL = "initial"
    M3 = "m3"
    INVALID_SAMPLE = "invalid_sample"
    HOLD_M3 = "hold_m3"
    INITIAL_FALLBACK = "initial_fallback"


class FeedbackReason(str, Enum):
    STAGED = "staged"
    APPLIED = "applied"
    NO_UPDATE = "no_update"
    REVOKED = "revoked"
    WRONG_SCHEMA = "wrong_schema"
    WRONG_COORDINATES = "wrong_coordinates"
    WRONG_SESSION = "wrong_session"
    WRONG_SENSOR_EPOCH = "wrong_sensor_epoch"
    WRONG_M3_EPOCH = "wrong_m3_epoch"
    UNKNOWN_FRAME = "unknown_frame"
    STALE_REFERENCE = "stale_reference"
    OFFSET_ECHO_MISMATCH = "offset_echo_mismatch"
    INVALID_TIMING = "invalid_timing"
    DUPLICATE = "duplicate"
    OUT_OF_ORDER = "out_of_order"
    MALFORMED = "malformed"
    INVALID_AXIS = "invalid_axis"
    UNOBSERVABLE = "unobservable"
    NON_FINITE = "non_finite"
    INVALID_VARIANCE = "invalid_variance"
    EXCESS_VARIANCE = "excess_variance"
    OUT_OF_RANGE = "out_of_range"
    UNKNOWN_UNCERTAINTY = "unknown_uncertainty"
    INVALID_INFORMATION = "invalid_information"
    REPEATED_INFORMATION = "repeated_information"
    INVALID_BASIS_SAMPLE = "invalid_basis_sample"
    INITIAL = "initial"
    UNCALIBRATED = "uncalibrated"
    FRESH_FEEDBACK_REQUIRED = "fresh_feedback_required"
    RESET_REQUIRED = "reset_required"
    HOLDING = "holding"
    INITIAL_FALLBACK = "initial_fallback"
    EXPIRED = "expired"
    STATE_EXPIRED = "state_expired"
    INFORMATION_EXPIRED = "information_expired"
    HOLD_EXPIRED = "hold_expired"
    VARIANCE_EXPIRED = "variance_expired"
    INITIAL_EXPIRED = "initial_expired"
    EXCESS_STEP = "excess_step"
    PREDICTION_ONLY = "prediction_only"
    CONFIRMING = "confirming"
    PREDICTION_VARIANCE = "prediction_variance"
    RESET_BARRIER = "reset_barrier"
    CALIBRATION_EVIDENCE_REUSED = "calibration_evidence_reused"


class RevocationReason(str, Enum):
    UNOBSERVABLE = "unobservable"
    FILTER_INVALID = "filter_invalid"
    SEED_INVALID = "seed_invalid"
    SENSOR_CHANGED = "sensor_changed"


class EvidenceSignal(str, Enum):
    R = "r"
    AX = "ax"
    AY = "ay"
    V = "v"
    STANDSTILL = "standstill"
    V_FL = "v_fl"
    V_FR = "v_fr"
    V_RL = "v_rl"
    V_RR = "v_rr"


def _counter(value):
    return type(value) is int and value >= 0


@dataclass(frozen=True)
class FrameId:
    session_id: str
    sensor_epoch: int
    cycle_id: int

    def __post_init__(self):
        if not isinstance(self.session_id, str) or not self.session_id:
            raise ValueError("nonempty session_id required")
        if not _counter(self.sensor_epoch) or not _counter(self.cycle_id):
            raise ValueError("epochs and cycles must be nonnegative integers")


@dataclass(frozen=True)
class EvidenceRef:
    frame_id: FrameId
    signal: EvidenceSignal
    source_t: float


@dataclass(frozen=True)
class AxisBiasEstimate:
    value: float | None
    valid: bool
    observable: bool
    variance: float | None
    uncertainty_kind: UncertaintyKind
    information_t: float | None
    information_seq: int | None
    evidence: tuple[EvidenceRef, ...] = ()


@dataclass(frozen=True)
class AxisFeedback:
    action: FeedbackAction
    estimate: AxisBiasEstimate
    reason: RevocationReason | None = None


@dataclass(frozen=True)
class BiasFeedback:
    schema: FeedbackSchema
    coordinate_contract: str
    m3_epoch: int
    sequence: int
    based_on: FrameId
    state_t: float
    produced_cycle: int
    not_before_cycle: int
    basis_offset_versions: tuple[int, int, int]
    r: AxisFeedback
    ax: AxisFeedback
    ay: AxisFeedback


@dataclass(frozen=True)
class M2InputFrame:
    frame_id: FrameId
    t: float
    coordinate_contract: str
    ego: GateSample
    ax: Signal | None
    ay: Signal | None


@dataclass(frozen=True)
class AxisCorrection:
    raw: Signal | None
    sample_valid: bool
    measurement_reason: str | None
    selected: AxisBiasEstimate | None
    estimate_approved: bool
    mode: CorrectionMode
    applied_offset: float | None
    corrected_value: float | None
    correction_applied: bool
    offset_version: int
    source_packet: tuple[int, int] | None
    approval_reason: FeedbackReason
    state_t: float | None = None
    information_approved_t: float | None = None
    expiry_reason: FeedbackReason | None = None


@dataclass(frozen=True)
class M2CorrectionFrame:
    schema: CorrectionSchema
    frame_id: FrameId
    t: float
    coordinate_contract: str
    r: AxisCorrection
    ax: AxisCorrection
    ay: AxisCorrection
    initialization: BiasResult
    m3_epoch: int | None = None
    m3_reset_reason: str | None = None

    @property
    def offset_versions(self):
        return (self.r.offset_version, self.ax.offset_version, self.ay.offset_version)


@dataclass(frozen=True)
class FeedbackDecision:
    header_accepted: bool
    reason: FeedbackReason
    received_cycle: int | None
    eligible_cycle: int | None
    r: FeedbackReason
    ax: FeedbackReason
    ay: FeedbackReason


@dataclass(frozen=True)
class SeedId:
    through_frame: FrameId
    m3_epoch: int

    def __post_init__(self):
        if not isinstance(self.through_frame, FrameId) or not _counter(self.m3_epoch):
            raise ValueError("typed seed frame and nonnegative M3 epoch required")


@dataclass(frozen=True)
class BiasSeed:
    seed_id: SeedId
    through_frame: FrameId
    state_t: float
    r_last_source_t: float
    ax_last_source_t: float | None
    ay_last_source_t: float | None
    r: AxisBiasEstimate
    ax: AxisBiasEstimate
    ay: AxisBiasEstimate


@dataclass(frozen=True)
class M3BiasInput:
    measurements: M2CorrectionFrame
    m3_epoch: int
    seed_id: SeedId | None
    update_sources: tuple[EvidenceRef, ...]
    bootstrap_barrier: bool


@dataclass(frozen=True)
class FeedbackPolicy:
    """Explicit integration settings, never production-calibrated defaults.

    Variances: r in (rad/s)^2; ax/ay in (m/s²)^2. Initial variance is a
    declared model prior, not a covariance inferred from initializer MAD.
    """

    coordinate_contract: str
    cycle_period_s: float
    timestamp_tolerance_s: float
    initial_yaw_variance_prior: float
    r_variance_cap: float
    ax_variance_cap: float
    ay_variance_cap: float
    r_max_abs_bias: float
    ax_max_abs_bias: float
    ay_max_abs_bias: float

    def __post_init__(self):
        if not isinstance(self.coordinate_contract, str) or not self.coordinate_contract:
            raise ValueError("coordinate contract required")
        for name, value in vars(self).items():
            if name == "coordinate_contract":
                continue
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
            if name != "timestamp_tolerance_s" and value == 0:
                raise ValueError(f"{name} must be positive")
        if self.timestamp_tolerance_s >= self.cycle_period_s / 2:
            raise ValueError("timestamp tolerance must be below half a cycle")
        if self.cycle_period_s != 0.01:
            raise ValueError("upstream 100 Hz processing grid required")
        if self.initial_yaw_variance_prior > self.r_variance_cap:
            raise ValueError("initial yaw variance prior exceeds yaw variance cap")


_AXES = ("r", "ax", "ay")


@dataclass(frozen=True)
class AxisLifecyclePolicy:
    """Explicit seconds and marginal variance units; q is variance/second."""

    max_state_age_s: float
    max_information_age_s: float
    max_hold_s: float
    variance_floor: float
    variance_growth_rate: float
    max_offset_step: float
    handover_confirmations: int

    def __post_init__(self):
        for name, value in vars(self).items():
            if name == "handover_confirmations":
                continue
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.variance_floor == 0:
            raise ValueError("positive variance floor required")
        if not _counter(self.handover_confirmations) or self.handover_confirmations < 1:
            raise ValueError("positive integer confirmation count required")


@dataclass(frozen=True)
class FeedbackLifecyclePolicy:
    r: AxisLifecyclePolicy
    ax: AxisLifecyclePolicy
    ay: AxisLifecyclePolicy
    initial_max_age_s: float
    initial_variance_cap: float
    initial_variance_growth_rate: float
    max_feedback_lag_cycles: int
    history_capacity: int

    def __post_init__(self):
        if not all(isinstance(getattr(self, a), AxisLifecyclePolicy) for a in _AXES):
            raise ValueError("per-axis lifecycle policies required")
        for name in ("initial_max_age_s", "initial_variance_cap", "initial_variance_growth_rate"):
            value = getattr(self, name)
            if not _finite_number(value) or value < 0:
                raise ValueError(f"{name} must be finite and nonnegative")
        if self.initial_variance_cap == 0:
            raise ValueError("positive initial variance cap required")
        if not _counter(self.max_feedback_lag_cycles) or self.max_feedback_lag_cycles < 1:
            raise ValueError("positive cycle lag required")
        if not _counter(self.history_capacity) or self.history_capacity < self.max_feedback_lag_cycles + 1:
            raise ValueError("history must cover allowed feedback lag plus current frame")


@dataclass(frozen=True)
class _ApprovedAxis:
    estimate: AxisBiasEstimate
    state_t: float
    information_approved_t: float
    sequence: int


@dataclass(frozen=True)
class _PendingAxis:
    offer: AxisFeedback
    sequence: int
    eligible_cycle: int
    state_t: float
    new_information: bool


class BiasFeedbackIntegrator:
    """Bounded single-threaded wrapper, preserving the initializer public API.

    Lifecycle mode uses <= 3 pending/active axis slots and configured bounded
    frame history. Legacy mode keeps the 5B.1 single-frame/single-cycle rules.
    """

    def __init__(self, initializer_config: YawBiasConfig, policy: FeedbackPolicy,
                 *, session_id: str, sensor_epoch: int, m3_epoch: int,
                 lifecycle: FeedbackLifecyclePolicy | None = None):
        if not isinstance(initializer_config, YawBiasConfig) or not isinstance(policy, FeedbackPolicy):
            raise ValueError("typed initializer configuration and feedback policy required")
        self._initializer = YawBiasInitializer(initializer_config)
        self._policy = policy
        self._lifecycle = lifecycle
        if lifecycle is not None:
            if not isinstance(lifecycle, FeedbackLifecyclePolicy):
                raise ValueError("typed lifecycle policy required")
            if policy.initial_yaw_variance_prior > lifecycle.initial_variance_cap:
                raise ValueError("initial variance prior exceeds lifecycle cap")
            for axis in _AXES:
                if getattr(lifecycle, axis).variance_floor > getattr(policy, f"{axis}_variance_cap"):
                    raise ValueError("variance floor exceeds cap")
        self._identity: FrameId | None = None
        self.reset(session_id=session_id, sensor_epoch=sensor_epoch, m3_epoch=m3_epoch)

    @property
    def policy(self):
        return self._policy

    @property
    def lifecycle(self):
        return self._lifecycle

    def reset(self, *, session_id: str, sensor_epoch: int, m3_epoch: int,
              reason: str = "coordinated reset"):
        identity = FrameId(session_id, sensor_epoch, 0)
        if not isinstance(reason, str):
            raise ValueError("text reset reason required")
        if not _counter(m3_epoch):
            raise ValueError("m3_epoch must be a nonnegative integer")
        if (self._identity is not None and session_id == self._identity.session_id
                and sensor_epoch <= self._identity.sensor_epoch):
            raise ValueError("full reset needs a new session or advancing sensor epoch")
        if self._identity is not None:
            self._initializer.reset(reason)
        self._identity, self._m3_epoch = identity, m3_epoch
        self._m3_reset_reason = reason
        self._next_cycle = 0
        self._last_frame: M2CorrectionFrame | None = None
        self._pending: dict[str, tuple[AxisFeedback, int, int] | _PendingAxis] = {}
        self._last_information: dict[str, tuple[float, int]] = {}
        self._m3_authority = {axis: False for axis in _AXES}
        self._versions = {axis: 0 for axis in _AXES}
        self._signatures = {axis: (CorrectionMode.PASSTHROUGH, 0.0) for axis in _AXES}
        self._last_sequence = -1
        self._blocked = False
        self._initial_information_t: float | None = None
        self._initial_estimate: AxisBiasEstimate | None = None
        self._initial_frame_id: FrameId | None = None
        self._initial_revoked = False
        self._active: dict[str, _ApprovedAxis] = {}
        self._history: OrderedDict[int, tuple[M2InputFrame, M2CorrectionFrame]] = OrderedDict()
        self._evidence_high_water = {axis: {} for axis in _AXES}
        self._last_offered_state = {}
        self._confirmations = {}
        self._m3_barrier_cycle = 0
        self._m3_started = False
        self._seed_offered: BiasSeed | None = None
        self._seed_consumed: SeedId | None = None
        self._seed_cutoffs = {}
        self._seed_through_cycle: int | None = None
        self._last_m3_input_cycle = -1
        self._m3_measurement_sources = {}

    def reset_m3(self, *, m3_epoch: int, reason: str = "M3 reset"):
        """Independent producer reset; never refreshes the initial seed lease."""
        if self.lifecycle is None:
            raise ValueError("M3-only reset requires lifecycle mode")
        if self._blocked:
            raise ValueError("global reset required after input discontinuity")
        if not _counter(m3_epoch) or m3_epoch <= self._m3_epoch:
            raise ValueError("M3 epoch must advance")
        if not isinstance(reason, str):
            raise ValueError("text reset reason required")
        self._m3_epoch = m3_epoch
        self._m3_reset_reason = reason
        self._pending.clear()
        self._active.clear()
        self._history.clear()
        self._confirmations.clear()
        self._last_information.clear()
        self._last_offered_state.clear()
        self._evidence_high_water = {axis: {} for axis in _AXES}
        self._last_sequence = -1
        self._m3_barrier_cycle = self._next_cycle
        self._m3_started = False
        self._seed_offered = None
        self._seed_consumed = None
        self._seed_cutoffs.clear()
        self._seed_through_cycle = None
        self._last_m3_input_cycle = -1
        self._m3_measurement_sources.clear()

    def offer_seed(self) -> BiasSeed | None:
        """Offer a prior once per M3 epoch, only before M3 begins processing.

        Repeated offers return the same immutable snapshot until acknowledged;
        expired seeds and late offers never reset a running filter implicitly.
        """
        if self.lifecycle is None or self._blocked:
            raise ValueError("active lifecycle session required")
        if self._m3_started or self._seed_consumed is not None or self._last_frame is None:
            return None
        estimate = self._initial_at(self._last_frame.t)
        if estimate is None:
            return None
        if self._seed_offered is None:
            unresolved = AxisBiasEstimate(None, False, False, None, UncertaintyKind.UNKNOWN, None, None)
            seed_id = SeedId(self._initial_frame_id, self._m3_epoch)
            self._seed_offered = BiasSeed(seed_id, self._initial_frame_id, self._last_frame.t,
                                          estimate.information_t, None, None, estimate, unresolved, unresolved)
        return self._seed_offered

    def acknowledge_seed(self, seed_id: SeedId):
        """Coordinator acknowledgement that this prior initialized M3 once.

        No M3 state/covariance is constructed here. The consumer must use a
        TOTAL yaw-bias prior and honor update_sources on subsequent frames.
        """
        if self.lifecycle is None or self._blocked or self._m3_started:
            raise ValueError("seed cannot initialize an active or blocked M3")
        if (self._seed_offered is None or seed_id != self._seed_offered.seed_id
                or seed_id.m3_epoch != self._m3_epoch or self._seed_consumed is not None
                or self._initial_at(self._last_frame.t) is None):
            raise ValueError("unknown, expired, consumed or old-epoch seed")
        self._seed_consumed = seed_id
        self._m3_started = True
        self._seed_through_cycle = self._seed_offered.through_frame.cycle_id
        self._seed_cutoffs[EvidenceSignal.R] = self._seed_offered.r_last_source_t
        self._m3_measurement_sources[EvidenceSignal.R] = self._seed_offered.r_last_source_t

    def prepare_m3_input(self) -> M3BiasInput:
        """Claim one issued frame; grant each healthy source observation once.

        M3 predicts at grid rate but must only assimilate update_sources.
        Calling this starts M3 without a seed if none was acknowledged.
        """
        if self.lifecycle is None or self._blocked or self._last_frame is None:
            raise ValueError("active issued lifecycle frame required")
        cycle = self._last_frame.frame_id.cycle_id
        if cycle < self._m3_barrier_cycle or cycle <= self._last_m3_input_cycle:
            raise ValueError("reset barrier or frame already claimed")
        entry = self._history.get(cycle)
        if entry is None:
            raise ValueError("issued frame not available after reset barrier")
        self._m3_started = True
        if self._seed_consumed is None:
            self._seed_offered = None
        self._last_m3_input_cycle = cycle
        barrier = self._seed_through_cycle is not None and cycle <= self._seed_through_cycle
        updates = []
        raw, frame = entry
        if not barrier:
            for source in EvidenceSignal:
                signal, max_age = self._evidence_signal(raw, source)
                if _signal_reason(source.value, signal, raw.t, max_age) is not None:
                    continue
                if source.value in _AXES and not getattr(frame, source.value).sample_valid:
                    continue
                if signal.source_t <= self._m3_measurement_sources.get(source, float("-inf")):
                    continue
                self._m3_measurement_sources[source] = signal.source_t
                updates.append(EvidenceRef(frame.frame_id, source, signal.source_t))
        return M3BiasInput(frame, self._m3_epoch, self._seed_consumed, tuple(updates), barrier)

    def _same_time(self, a, b):
        return _finite_number(a) and _finite_number(b) and abs(a - b) <= self.policy.timestamp_tolerance_s

    def _header_reason(self, packet):
        if not isinstance(packet, BiasFeedback) or not isinstance(packet.based_on, FrameId):
            return FeedbackReason.MALFORMED
        if packet.schema is not FeedbackSchema.TOTAL_RAW_SI_V1:
            return FeedbackReason.WRONG_SCHEMA
        if packet.coordinate_contract != self.policy.coordinate_contract:
            return FeedbackReason.WRONG_COORDINATES
        if packet.based_on.session_id != self._identity.session_id:
            return FeedbackReason.WRONG_SESSION
        if packet.based_on.sensor_epoch != self._identity.sensor_epoch:
            return FeedbackReason.WRONG_SENSOR_EPOCH
        if not _counter(packet.m3_epoch) or packet.m3_epoch != self._m3_epoch:
            return FeedbackReason.WRONG_M3_EPOCH
        if self._blocked:
            return FeedbackReason.RESET_REQUIRED
        if self._last_frame is None:
            return FeedbackReason.UNKNOWN_FRAME
        last = self._last_frame
        if self.lifecycle:
            if packet.based_on.cycle_id < self._m3_barrier_cycle:
                return FeedbackReason.RESET_BARRIER
            if packet.based_on.cycle_id > last.frame_id.cycle_id:
                return FeedbackReason.UNKNOWN_FRAME
            if self._next_cycle - packet.based_on.cycle_id > self.lifecycle.max_feedback_lag_cycles:
                return FeedbackReason.STALE_REFERENCE
            stored = self._history.get(packet.based_on.cycle_id)
            if stored is None or stored[1].frame_id != packet.based_on:
                return FeedbackReason.UNKNOWN_FRAME
            basis = stored[1]
        else:
            if packet.based_on.cycle_id < last.frame_id.cycle_id:
                return FeedbackReason.STALE_REFERENCE
            if packet.based_on != last.frame_id:
                return FeedbackReason.UNKNOWN_FRAME
            basis = last
        if (type(packet.basis_offset_versions) is not tuple
                or len(packet.basis_offset_versions) != 3
                or not all(_counter(v) for v in packet.basis_offset_versions)):
            return FeedbackReason.MALFORMED
        if packet.basis_offset_versions != basis.offset_versions:
            return FeedbackReason.OFFSET_ECHO_MISMATCH
        timing_valid = (packet.based_on.cycle_id <= packet.produced_cycle <= last.frame_id.cycle_id
                        and packet.not_before_cycle == packet.produced_cycle + 1) if (
                            _counter(packet.produced_cycle) and _counter(packet.not_before_cycle)) else False
        if not self.lifecycle:
            timing_valid = timing_valid and packet.produced_cycle == last.frame_id.cycle_id and packet.not_before_cycle == self._next_cycle
        if not timing_valid or not self._same_time(packet.state_t, basis.t):
            return FeedbackReason.INVALID_TIMING
        if not _counter(packet.sequence):
            return FeedbackReason.MALFORMED
        if packet.sequence == self._last_sequence:
            return FeedbackReason.DUPLICATE
        if packet.sequence < self._last_sequence:
            return FeedbackReason.OUT_OF_ORDER
        return None

    def _axis_reason(self, axis, proposal, packet=None):
        if not isinstance(proposal, AxisFeedback) or not isinstance(proposal.estimate, AxisBiasEstimate):
            return FeedbackReason.MALFORMED
        estimate = proposal.estimate
        if not isinstance(proposal.action, FeedbackAction):
            return FeedbackReason.INVALID_AXIS
        if proposal.action is not FeedbackAction.REVOKE and proposal.reason is not None:
            return FeedbackReason.INVALID_AXIS
        if (self.lifecycle and proposal.action is not FeedbackAction.NO_UPDATE
                and packet.state_t < self._last_offered_state.get(axis, float("-inf"))):
            return FeedbackReason.OUT_OF_ORDER
        if proposal.action in (FeedbackAction.NO_UPDATE, FeedbackAction.REVOKE):
            if (estimate.valid is not False or estimate.observable is not False
                    or estimate.value is not None or estimate.variance is not None
                    or estimate.uncertainty_kind is not UncertaintyKind.UNKNOWN
                    or estimate.information_t is not None or estimate.information_seq is not None
                    or estimate.evidence != ()):
                return FeedbackReason.INVALID_AXIS
            if (self.lifecycle and proposal.action is FeedbackAction.REVOKE
                    and not isinstance(proposal.reason, RevocationReason)):
                return FeedbackReason.INVALID_AXIS
            return (FeedbackReason.NO_UPDATE if proposal.action is FeedbackAction.NO_UPDATE
                    else FeedbackReason.REVOKED)
        if proposal.action is not FeedbackAction.ESTIMATE:
            return FeedbackReason.INVALID_AXIS
        if estimate.valid is not True:
            return FeedbackReason.INVALID_AXIS
        if estimate.observable is not True:
            return FeedbackReason.UNOBSERVABLE
        if not _finite_number(estimate.value):
            return FeedbackReason.NON_FINITE
        if abs(estimate.value) > getattr(self.policy, f"{axis}_max_abs_bias"):
            return FeedbackReason.OUT_OF_RANGE
        if estimate.uncertainty_kind is not UncertaintyKind.FILTER_COVARIANCE:
            return FeedbackReason.UNKNOWN_UNCERTAINTY
        if not _finite_number(estimate.variance) or estimate.variance <= 0:
            return FeedbackReason.INVALID_VARIANCE
        if estimate.variance > getattr(self.policy, f"{axis}_variance_cap"):
            return FeedbackReason.EXCESS_VARIANCE
        if self.lifecycle:
            return self._full_axis_reason(axis, estimate, packet)
        if estimate.evidence != ():
            return FeedbackReason.INVALID_INFORMATION
        basis = getattr(self._last_frame, axis)
        if not basis.sample_valid or basis.raw is None:
            return FeedbackReason.INVALID_BASIS_SAMPLE
        if (not self._same_time(estimate.information_t, basis.raw.source_t)
                or not _counter(estimate.information_seq)):
            return FeedbackReason.INVALID_INFORMATION
        previous = self._last_information.get(axis)
        if previous and (basis.raw.source_t <= previous[0] or estimate.information_seq <= previous[1]):
            return FeedbackReason.REPEATED_INFORMATION
        return FeedbackReason.STAGED

    def _evidence_signal(self, raw, signal):
        config = self._initializer.config
        if signal in (EvidenceSignal.AX, EvidenceSignal.AY):
            return getattr(raw, signal.value), config.accel_max_age_s
        if signal is EvidenceSignal.R:
            return raw.ego.r, config.gate.yaw_max_age_s
        if signal is EvidenceSignal.STANDSTILL:
            return raw.ego.standstill, config.gate.standstill_max_age_s
        if signal is EvidenceSignal.V:
            return raw.ego.v, config.gate.speed_max_age_s
        if signal in (EvidenceSignal.V_FL, EvidenceSignal.V_FR, EvidenceSignal.V_RL, EvidenceSignal.V_RR):
            wheels = raw.ego.wheels
            index = (EvidenceSignal.V_FL, EvidenceSignal.V_FR, EvidenceSignal.V_RL, EvidenceSignal.V_RR).index(signal)
            return (wheels[index] if wheels is not None and len(wheels) == 4 else None), config.gate.speed_max_age_s
        return None, 0.0

    def _resolve_evidence(self, estimate, packet):
        refs = estimate.evidence
        if type(refs) is not tuple or not 1 <= len(refs) <= len(EvidenceSignal):
            return None
        canonical, sources = [], set()
        for ref in refs:
            if (not isinstance(ref, EvidenceRef) or not isinstance(ref.frame_id, FrameId)
                    or not isinstance(ref.signal, EvidenceSignal) or ref.signal in sources
                    or ref.frame_id.session_id != self._identity.session_id
                    or ref.frame_id.sensor_epoch != self._identity.sensor_epoch
                    or ref.frame_id.cycle_id > packet.based_on.cycle_id):
                return None
            entry = self._history.get(ref.frame_id.cycle_id)
            if entry is None or entry[1].frame_id != ref.frame_id:
                return None
            raw, corrected = entry
            if ref.signal.value in _AXES and not getattr(corrected, ref.signal.value).sample_valid:
                return None
            signal, max_age = self._evidence_signal(raw, ref.signal)
            if (_signal_reason(ref.signal.value, signal, raw.t, max_age) is not None
                    or not self._same_time(ref.source_t, signal.source_t)):
                return None
            canonical.append(replace(ref, source_t=signal.source_t))
            sources.add(ref.signal)
        if not self._same_time(estimate.information_t, max(ref.source_t for ref in canonical)):
            return None
        return tuple(canonical)

    def _full_axis_reason(self, axis, estimate, packet):
        if self._seed_through_cycle is not None and packet.based_on.cycle_id <= self._seed_through_cycle:
            return FeedbackReason.CALIBRATION_EVIDENCE_REUSED
        if (not _finite_number(estimate.information_t) or estimate.information_t > packet.state_t
                or not _counter(estimate.information_seq)):
            return FeedbackReason.INVALID_INFORMATION
        next_t = self._last_frame.t + self.policy.cycle_period_s
        p = getattr(self.lifecycle, axis)
        if next_t - packet.state_t > p.max_state_age_s + self.policy.timestamp_tolerance_s:
            return FeedbackReason.STATE_EXPIRED
        if next_t - estimate.information_t > p.max_information_age_s + self.policy.timestamp_tolerance_s:
            return FeedbackReason.INFORMATION_EXPIRED
        last_state = self._last_offered_state.get(axis)
        if last_state is not None and packet.state_t < last_state:
            return FeedbackReason.OUT_OF_ORDER
        previous = self._last_information.get(axis)
        if previous and estimate.information_seq == previous[1]:
            active = self._active.get(axis)
            if (active is None or estimate.information_seq != active.estimate.information_seq
                    or not self._same_time(estimate.information_t, active.estimate.information_t)
                    or estimate.evidence != active.estimate.evidence
                    or estimate.value != active.estimate.value or packet.state_t <= active.state_t):
                return FeedbackReason.REPEATED_INFORMATION
            minimum_variance = (max(active.estimate.variance, p.variance_floor)
                                + p.variance_growth_rate * (packet.state_t - active.state_t))
            if estimate.variance < minimum_variance:
                return FeedbackReason.PREDICTION_VARIANCE
            return FeedbackReason.PREDICTION_ONLY
        if previous and (estimate.information_seq < previous[1] or estimate.information_t < previous[0]):
            return FeedbackReason.REPEATED_INFORMATION
        canonical = self._resolve_evidence(estimate, packet)
        if canonical is None:
            return FeedbackReason.INVALID_INFORMATION
        for ref in canonical:
            if ref.source_t <= self._seed_cutoffs.get(ref.signal, float("-inf")):
                return FeedbackReason.CALIBRATION_EVIDENCE_REUSED
            if ref.source_t <= self._evidence_high_water[axis].get(ref.signal, float("-inf")):
                return FeedbackReason.REPEATED_INFORMATION
        return FeedbackReason.STAGED

    def stage_feedback(self, packet: BiasFeedback) -> FeedbackDecision:
        """Validate issued-frame provenance and stage for a FUTURE latch.

        This serial API takes no caller-provided receipt cycle. Header sequence
        is consumed even if an axis fails. Invalid actionable offers cancel
        their pending slot; lifecycle NO_UPDATE preserves that slot. Active
        approved biases survive rejection only within their independent lease.
        Staging never mutates issued correction frames.
        """
        received = self._last_frame.frame_id.cycle_id if self._last_frame else None
        reason = self._header_reason(packet)
        if reason is not None:
            return FeedbackDecision(False, reason, received, None, reason, reason, reason)
        self._last_sequence = packet.sequence
        if self.lifecycle:
            self._m3_started = True
            if self._seed_consumed is None:
                self._seed_offered = None
        reasons = {}
        for axis in _AXES:
            proposal = getattr(packet, axis)
            decision = self._axis_reason(axis, proposal, packet)
            reasons[axis] = decision
            if self.lifecycle:
                if decision in (FeedbackReason.STAGED, FeedbackReason.PREDICTION_ONLY, FeedbackReason.REVOKED):
                    if decision is FeedbackReason.STAGED:
                        canonical = self._resolve_evidence(proposal.estimate, packet)
                        proposal = replace(proposal, estimate=replace(proposal.estimate, evidence=canonical,
                                                                      information_t=max(r.source_t for r in canonical)))
                        for ref in canonical:
                            self._evidence_high_water[axis][ref.signal] = ref.source_t
                        self._last_information[axis] = (proposal.estimate.information_t, proposal.estimate.information_seq)
                    self._pending[axis] = _PendingAxis(proposal, packet.sequence, self._next_cycle,
                                                       packet.state_t, decision is FeedbackReason.STAGED)
                    self._last_offered_state[axis] = packet.state_t
                elif decision is not FeedbackReason.NO_UPDATE:
                    self._pending.pop(axis, None)
                    self._confirmations.pop(axis, None)
                continue
            self._pending.pop(axis, None)
            if decision in (FeedbackReason.STAGED, FeedbackReason.REVOKED):
                self._pending[axis] = (proposal, packet.sequence, self._next_cycle)
            if decision is FeedbackReason.STAGED:
                # Use the exact issued source observation, not an approximately
                # matching publication timestamp that can be nudged repeatedly.
                self._last_information[axis] = (getattr(self._last_frame, axis).raw.source_t,
                                                 proposal.estimate.information_seq)
        return FeedbackDecision(True, FeedbackReason.STAGED, received, self._next_cycle,
                                reasons["r"], reasons["ax"], reasons["ay"])

    @staticmethod
    def _signal_shape(signal):
        if signal is None:
            return True
        return (isinstance(signal, Signal) and type(signal.valid) is bool
                and (signal.value is None or type(signal.value) in (int, float, bool))
                and (signal.source_t is None or type(signal.source_t) in (int, float)))

    def _validate_input(self, raw):
        if self._blocked:
            raise ValueError("coordinated reset required after an invalid input frame")
        if not isinstance(raw, M2InputFrame) or not isinstance(raw.frame_id, FrameId):
            raise ValueError("M2InputFrame with FrameId required")
        expected = FrameId(self._identity.session_id, self._identity.sensor_epoch, self._next_cycle)
        if raw.frame_id != expected or raw.coordinate_contract != self.policy.coordinate_contract:
            raise ValueError("input session, epoch, cycle or coordinates mismatch")
        if not isinstance(raw.ego, GateSample) or not self._same_time(raw.t, raw.ego.t):
            raise ValueError("finite matching grid timestamps required")
        if raw.t + self.policy.cycle_period_s <= raw.t:
            raise ValueError("sample clock cannot represent the processing period")
        if self._last_frame and raw.t <= self._last_frame.t:
            raise ValueError("strictly increasing processing time required")
        if self._last_frame and not self._same_time(raw.t, self._last_frame.t + self.policy.cycle_period_s):
            raise ValueError("nonconsecutive grid time; reset required")
        signals = (raw.ego.standstill, raw.ego.v, raw.ego.r, raw.ax, raw.ay)
        if raw.ego.wheels is not None:
            if type(raw.ego.wheels) is not tuple:
                raise ValueError("immutable wheel tuple required")
            signals += raw.ego.wheels
        if not all(self._signal_shape(s) for s in signals):
            raise ValueError("immutable scalar Signal records required")

    def _correct(self, axis, signal, healthy, measurement_reason, selected, mode, packet, reason):
        approved = selected is not None
        offset = selected.value if approved else 0.0
        authority = (CorrectionMode.M3 if mode is CorrectionMode.HOLD_M3 else
                     CorrectionMode.INITIAL if mode is CorrectionMode.INITIAL_FALLBACK else mode)
        signature = (authority, offset)
        if signature != self._signatures[axis]:
            self._versions[axis] += 1
            self._signatures[axis] = signature
        corrected = signal.value - offset if healthy else None
        if corrected is not None and not _finite_number(corrected):
            healthy, corrected, measurement_reason = False, None, "non_finite_correction"
        return AxisCorrection(
            signal, healthy, measurement_reason, selected, approved,
            mode if healthy else CorrectionMode.INVALID_SAMPLE,
            offset if healthy else None, corrected, healthy and approved,
            self._versions[axis], packet, reason,
        )

    def _aged(self, axis, active, t):
        p = getattr(self.lifecycle, axis)
        estimate = active.estimate
        variance = max(estimate.variance, p.variance_floor) + p.variance_growth_rate * max(0.0, t - active.state_t)
        # Boundary tolerance applies only to floating elapsed-time arithmetic.
        if t - active.state_t > p.max_state_age_s + self.policy.timestamp_tolerance_s:
            reason = FeedbackReason.STATE_EXPIRED
        elif t - estimate.information_t > p.max_information_age_s + self.policy.timestamp_tolerance_s:
            reason = FeedbackReason.INFORMATION_EXPIRED
        elif t - active.information_approved_t > p.max_hold_s + self.policy.timestamp_tolerance_s:
            reason = FeedbackReason.HOLD_EXPIRED
        elif not _finite_number(variance) or variance > getattr(self.policy, f"{axis}_variance_cap"):
            reason = FeedbackReason.VARIANCE_EXPIRED
        else:
            reason = None
        return replace(estimate, variance=variance), reason

    def _initial_at(self, t):
        if self._initial_estimate is None or self._initial_revoked:
            return None
        estimate = self._initial_estimate
        variance = estimate.variance + self.lifecycle.initial_variance_growth_rate * max(0.0, t - estimate.information_t)
        if (t - estimate.information_t > self.lifecycle.initial_max_age_s + self.policy.timestamp_tolerance_s
                or not _finite_number(variance) or variance > self.lifecycle.initial_variance_cap
                or abs(estimate.value) > self.policy.r_max_abs_bias):
            return None
        return replace(estimate, variance=variance)

    def _lifecycle_selection(self, axis, proposal, t):
        expiry, promoted = None, False
        previous = self._active.get(axis)
        if previous:
            _, previous_expiry = self._aged(axis, previous, t)
            # New information after a lapse requires the handover gate again.
            # A timely prediction may refresh posterior state time, but never
            # information/hold lifetime or its covariance-growth requirements.
            if previous_expiry and (proposal is None or proposal.new_information
                                    or previous_expiry is not FeedbackReason.STATE_EXPIRED):
                self._active.pop(axis, None)
                self._confirmations.pop(axis, None)
                expiry = previous_expiry
        if proposal:
            offer, sequence, eligible, state_t = (proposal.offer, proposal.sequence,
                                                 proposal.eligible_cycle, proposal.state_t)
            if eligible <= self._next_cycle:
                if offer.action is FeedbackAction.REVOKE:
                    self._active.pop(axis, None)
                    self._m3_authority[axis] = True
                    self._confirmations.pop(axis, None)
                    expiry = FeedbackReason.REVOKED
                    if offer.reason in (RevocationReason.SEED_INVALID, RevocationReason.SENSOR_CHANGED):
                        self._initial_revoked = True
                else:
                    previous = self._active.get(axis)
                    lost_prediction_anchor = not proposal.new_information and previous is None
                    information_approved_t = (t if proposal.new_information else
                                              previous.information_approved_t if previous else t)
                    candidate = _ApprovedAxis(offer.estimate, state_t, information_approved_t, sequence)
                    _, failure = self._aged(axis, candidate, t)
                    if lost_prediction_anchor:
                        failure = expiry or FeedbackReason.REPEATED_INFORMATION
                    previous_offset = self._signatures[axis][1]
                    if abs(offer.estimate.value - previous_offset) > getattr(self.lifecycle, axis).max_offset_step:
                        failure = FeedbackReason.EXCESS_STEP
                    if failure is None:
                        required = getattr(self.lifecycle, axis).handover_confirmations
                        if previous is None:
                            count, last_cycle = self._confirmations.get(axis, (0, -2))
                            count = count + 1 if last_cycle == self._next_cycle - 1 else 1
                            self._confirmations[axis] = (count, self._next_cycle)
                            if not proposal.new_information or count < required:
                                failure = FeedbackReason.CONFIRMING
                        if failure is None:
                            self._active[axis] = candidate
                            self._m3_authority[axis] = True
                            promoted = proposal.new_information
                            self._confirmations.pop(axis, None)
                        else:
                            expiry = failure
                    else:
                        expiry = failure
                        self._confirmations.pop(axis, None)
        active = self._active.get(axis)
        if active:
            selected, failure = self._aged(axis, active, t)
            if failure is None:
                return (selected, CorrectionMode.M3 if promoted else CorrectionMode.HOLD_M3,
                        (self._m3_epoch, active.sequence), FeedbackReason.APPLIED if promoted else FeedbackReason.HOLDING,
                        active.state_t, active.information_approved_t, expiry)
            expiry = failure
            self._active.pop(axis, None)
            self._confirmations.pop(axis, None)
        if axis == "r":
            initial = self._initial_at(t)
            if initial:
                fallback = self._m3_authority[axis]
                return (initial, CorrectionMode.INITIAL_FALLBACK if fallback else CorrectionMode.INITIAL,
                        None, FeedbackReason.INITIAL_FALLBACK if fallback else FeedbackReason.INITIAL,
                        initial.information_t, None, expiry)
        expired = expiry is not None or (axis == "r" and self._initial_estimate is not None)
        return (None, CorrectionMode.PASSTHROUGH, None,
                FeedbackReason.EXPIRED if expired else FeedbackReason.UNCALIBRATED,
                None, None, expiry or (FeedbackReason.INITIAL_EXPIRED if expired else None))

    def process(self, raw: M2InputFrame) -> M2CorrectionFrame:
        """Freeze staged selection, run baseline on RAW, issue one final frame.

        Structural/time discontinuities fail closed and require full reset.
        Missing/stale/NaN signals remain measurement-health failures handled by
        the existing initializer, not fabricated values or automatic resets.
        """
        try:
            self._validate_input(raw)
        except ValueError:
            self._pending.clear()
            self._blocked = True
            raise
        pending, self._pending = self._pending, {}
        if self.lifecycle and any(p.offer.action is FeedbackAction.REVOKE
                                  and p.offer.reason is RevocationReason.SENSOR_CHANGED
                                  for p in pending.values()):
            self._initial_revoked = True
            self._active.clear()
            self._confirmations.clear()
            self._blocked = True
            raise ValueError("sensor change requires a new global session or sensor epoch")
        initial = self._initializer.update(raw.ego, ax=raw.ax, ay=raw.ay)
        if self.lifecycle and initial.valid_yaw_bias and self._initial_estimate is None:
            self._initial_information_t = raw.ego.r.source_t
            self._initial_frame_id = raw.frame_id
            self._initial_estimate = AxisBiasEstimate(initial.bias_r, True, True,
                                                      self.policy.initial_yaw_variance_prior,
                                                      UncertaintyKind.MODEL_PRIOR,
                                                      self._initial_information_t, 0)
        corrections = {}
        for axis in _AXES:
            if self.lifecycle:
                selection = self._lifecycle_selection(axis, pending.get(axis), raw.t)
                selected, mode, packet, reason, state_t, information_approved_t, expiry = selection
                signal = raw.ego.r if axis == "r" else getattr(raw, axis)
                health_reason = getattr(initial, f"{axis}_sample_reason")
                result = self._correct(axis, signal, getattr(initial, f"valid_{axis}_sample"),
                                       health_reason.value if health_reason else None,
                                       selected, mode, packet, reason)
                corrections[axis] = replace(result, state_t=state_t,
                                            information_approved_t=information_approved_t, expiry_reason=expiry)
                continue
            selected, mode, packet = None, CorrectionMode.PASSTHROUGH, None
            reason = (FeedbackReason.FRESH_FEEDBACK_REQUIRED if self._m3_authority[axis]
                      else FeedbackReason.UNCALIBRATED)
            proposal = pending.get(axis)
            if proposal and proposal[2] == raw.frame_id.cycle_id:
                offer, sequence, _ = proposal
                self._m3_authority[axis] = True
                packet = (self._m3_epoch, sequence)
                if offer.action is FeedbackAction.ESTIMATE:
                    selected, mode, reason = offer.estimate, CorrectionMode.M3, FeedbackReason.APPLIED
                else:
                    reason = FeedbackReason.REVOKED
            elif axis == "r" and not self._m3_authority[axis] and initial.valid_yaw_bias:
                # Public acceptance-frame input supplies evidence endpoint; no
                # private initializer state is inspected or overwritten.
                if self._initial_information_t is None:
                    self._initial_information_t = raw.ego.r.source_t
                selected = AxisBiasEstimate(initial.bias_r, True, True,
                                            self.policy.initial_yaw_variance_prior,
                                            UncertaintyKind.MODEL_PRIOR,
                                            self._initial_information_t, 0)
                mode, reason = CorrectionMode.INITIAL, FeedbackReason.INITIAL
                if abs(selected.value) > self.policy.r_max_abs_bias:
                    selected, mode, reason = None, CorrectionMode.PASSTHROUGH, FeedbackReason.OUT_OF_RANGE
            signal = raw.ego.r if axis == "r" else getattr(raw, axis)
            healthy = getattr(initial, f"valid_{axis}_sample")
            health_reason = getattr(initial, f"{axis}_sample_reason")
            corrections[axis] = self._correct(axis, signal, healthy,
                                              health_reason.value if health_reason else None,
                                              selected, mode, packet, reason)
        result = M2CorrectionFrame(CorrectionSchema.WITH_OFFSET_SI_V1, raw.frame_id,
                                   raw.t, raw.coordinate_contract, corrections["r"],
                                   corrections["ax"], corrections["ay"], initial,
                                   self._m3_epoch, self._m3_reset_reason)
        self._last_frame = result
        if self.lifecycle:
            self._history[raw.frame_id.cycle_id] = (raw, result)
            while len(self._history) > self.lifecycle.history_capacity:
                self._history.popitem(last=False)
        self._next_cycle += 1
        return result
