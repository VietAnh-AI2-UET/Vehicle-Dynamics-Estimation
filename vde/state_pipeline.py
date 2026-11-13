"""Reusable M2/M3 composition with explicit settings; no files or scoring."""

from dataclasses import asdict, dataclass
from time import perf_counter_ns

from .bias_feedback import (
    AxisLifecyclePolicy, BiasFeedbackIntegrator, FeedbackLifecyclePolicy,
    FeedbackDecision, FeedbackPolicy, M2CorrectionFrame, M2InputFrame,
)
from .bias_removal import Signal, StandstillGateConfig, WheelProfile, YawBiasConfig
from .state_estimator import (
    EKFConfig, EKFInput, EKFResult, ModelAssumptions, NominalVehicleParameters, VehicleStateEKF,
)


@dataclass(frozen=True)
class EgoSample:
    raw: M2InputFrame
    steering_wheel_angle: Signal
    m3_epoch: int


@dataclass(frozen=True)
class PipelineSettings:
    nominal: NominalVehicleParameters
    ekf: EKFConfig
    assumptions: ModelAssumptions
    initializer: YawBiasConfig
    feedback: FeedbackPolicy
    lifecycle: FeedbackLifecyclePolicy
    start_mode: str

    def __post_init__(self):
        if self.start_mode not in ("wait_for_seed", "immediate"):
            raise ValueError("explicit wait_for_seed or immediate start mode required")
        if (self.ekf.coordinate_contract != self.feedback.coordinate_contract
                or self.ekf.period_s != self.feedback.cycle_period_s
                or self.ekf.period_s != .01):
            raise ValueError("matching 100 Hz coordinate and cycle contracts required")

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        initial = dict(data["initializer"])
        gate = dict(initial["gate"])
        gate["wheel_profile"] = WheelProfile(gate["wheel_profile"])
        initial["gate"] = StandstillGateConfig(**gate)
        life = dict(data["lifecycle"])
        for axis in ("r", "ax", "ay"):
            life[axis] = AxisLifecyclePolicy(**life[axis])
        return cls(NominalVehicleParameters(**data["nominal"]), EKFConfig(**data["ekf"]),
                   ModelAssumptions(**data["assumptions"]), YawBiasConfig(**initial),
                   FeedbackPolicy(**data["feedback"]), FeedbackLifecyclePolicy(**life), data["start_mode"])


@dataclass(frozen=True)
class PipelineOutcome:
    correction: M2CorrectionFrame
    estimate: EKFResult | None
    decision: FeedbackDecision | None
    seed_consumed: bool
    reset: str | None
    elapsed_ms: float


class PipelineRunner:
    """Serial M2 -> M3 -> stage F[k] -> next-cycle C[k+1]. No scoring access."""

    def __init__(self, settings):
        self.settings = settings
        self.m2 = self.m3 = None
        self._identity = None

    def step(self, sample: EgoSample, *, deliver_feedback=True):
        start = perf_counter_ns()
        raw, settings = sample.raw, self.settings
        identity = (raw.frame_id.session_id, raw.frame_id.sensor_epoch, sample.m3_epoch)
        reset = None
        if self._identity is None or identity[:2] != self._identity[:2]:
            if (self._identity is not None and identity[0] == self._identity[0]
                    and identity[1] <= self._identity[1]):
                raise ValueError("sensor epoch must advance within a session")
            if raw.frame_id.cycle_id != 0:
                raise ValueError("global session/epoch must begin at cycle zero")
            self.m2 = BiasFeedbackIntegrator(settings.initializer, settings.feedback,
                                             session_id=identity[0], sensor_epoch=identity[1],
                                             m3_epoch=identity[2], lifecycle=settings.lifecycle)
            self.m3 = None
            reset = "global"
        elif identity[2] != self._identity[2]:
            self.m2.reset_m3(m3_epoch=identity[2])
            self.m3 = None
            reset = "m3_only"
        self._identity = identity
        corrected = self.m2.process(raw)
        consumed = False
        if self.m3 is None:
            seed = self.m2.offer_seed() if settings.start_mode == "wait_for_seed" else None
            if seed is not None or settings.start_mode == "immediate":
                candidate = VehicleStateEKF(settings.nominal, settings.ekf, settings.assumptions,
                                             session_id=identity[0], sensor_epoch=identity[1],
                                             m3_epoch=identity[2], seed=seed)
                if seed is not None:
                    self.m2.acknowledge_seed(seed.seed_id)
                    consumed = True
                self.m3 = candidate
        estimate = decision = None
        if self.m3 is not None:
            m3_input = self.m2.prepare_m3_input()
            estimate = self.m3.update(EKFInput(m3_input, raw.ego.v, sample.steering_wheel_angle))
            if deliver_feedback:
                decision = self.m2.stage_feedback(estimate.feedback)
        return PipelineOutcome(corrected, estimate, decision, consumed, reset,
                               (perf_counter_ns()-start)/1e6)

    def retained_counts(self):
        """Read-only instrumentation of retained structures, not heap bytes."""
        initial = self.m2._initializer
        result = dict(frame_history=len(self.m2._history), pending_axes=len(self.m2._pending),
                      active_axes=len(self.m2._active), candidate_samples=len(initial._window))
        if self.m3 is not None:
            result.update(control_entries=len(self.m3._controls),
                          numeric_state_bytes=self.m3._x.nbytes+self.m3._p.nbytes)
        return result
