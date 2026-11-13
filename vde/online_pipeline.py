"""Member B integration API: one declared frame in, independent statuses out.

No file readers, simulator/benchmark imports, references or hidden calibration
defaults. M2/M3 -> M5 -> M6 -> parameter selection; M9 is independent and may
be unknown while state/parameter processing continues. Missing correction
closes adaptation; missing torque never becomes a hands-off/zero estimate.
"""

from dataclasses import asdict, dataclass

from .driver_torque import (
    DriverTorqueConfig, DriverTorqueEstimator, DriverTorqueResult, HandsOnState, TorqueFrame, TorqueReason,
)
from .bias_removal import _finite_number
from .excitation_adapter import AdapterResult, DeclaredLateralCorrection, M5ReplayAdapter
from .excitation_gate import ExcitationConfig, TemporalExcitationConfig
from .excitation_richness import RichnessConfig
from .parameter_rls import CorneringRLS, RLSConfig, RLSResult
from .parameter_selection import ParameterSelection, select_parameters
from .state_pipeline import EgoSample, PipelineOutcome, PipelineSettings, PipelineRunner
from .yaw_derivative import CorrectedYawDerivative, aligned_observation


@dataclass(frozen=True)
class OnlineConfig:
    state: PipelineSettings
    temporal: TemporalExcitationConfig
    richness: RichnessConfig
    rls: RLSConfig
    driver: DriverTorqueConfig
    allow_declared_ay_correction: bool = False
    driver_actor: str = "unknown"

    def __post_init__(self):
        for name, kind in (("state", PipelineSettings), ("temporal", TemporalExcitationConfig),
                           ("richness", RichnessConfig), ("rls", RLSConfig), ("driver", DriverTorqueConfig)):
            if not isinstance(getattr(self, name), kind):
                raise ValueError(f"validated {name} configuration required")
        if type(self.allow_declared_ay_correction) is not bool:
            raise ValueError("explicit boolean correction permission required")
        if self.driver_actor not in ("unknown", "robot", "human", "simulated_driver"):
            raise ValueError("declared driver actor required")

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        data = dict(data)
        data["state"] = PipelineSettings.from_dict(data["state"])
        temporal = dict(data["temporal"])
        temporal["entry"] = ExcitationConfig(**temporal["entry"])
        data["temporal"] = TemporalExcitationConfig(**temporal)
        data["richness"] = RichnessConfig(**data["richness"])
        data["rls"] = RLSConfig(**data["rls"])
        data["driver"] = DriverTorqueConfig(**data["driver"])
        return cls(**data)


@dataclass(frozen=True)
class OnlineFrame:
    ego: EgoSample
    clock_id: str
    corrected_ay: DeclaredLateralCorrection | None = None
    torque: TorqueFrame | None = None


@dataclass(frozen=True)
class OnlineResult:
    state: PipelineOutcome
    excitation: AdapterResult
    adaptation: RLSResult
    parameters: ParameterSelection
    driver: DriverTorqueResult
    prerequisites: tuple[str, ...]
    reset: str | None
    clock_id: str

    def as_dict(self):
        """Small JSON-safe UI contract; unavailable estimates remain null."""
        estimate, mapped, selected = self.state.estimate, self.excitation, self.parameters
        valid = selected.state_valid
        return dict(
            schema="VDE_MEMBER_B_OUTPUT_V1", frame_id=asdict(selected.frame_id), m3_epoch=selected.m3_epoch,
            t=selected.t, clock_id=self.clock_id, reset=self.reset,
            state=dict(valid=valid, health=estimate.health.value if estimate else "unavailable",
                       reason=estimate.reason if estimate else "waiting_for_initialization",
                       m3_lateral_valid=estimate.lateral_valid if estimate else False,
                       vy_mps=estimate.vy_mps if valid else None,
                       yaw_rate_radps=estimate.yaw_rate_radps if valid else None,
                       beta_rad=estimate.sideslip_rad if valid else None,
                       yaw_bias_valid=estimate.yaw_bias_valid if estimate else False,
                       yaw_bias_radps=estimate.total_yaw_bias_radps if estimate and estimate.yaw_bias_valid else None,
                       bank_rad=None, grade_rad=None, ax_bias_mps2=None, ay_bias_mps2=None),
            gate=dict(open=mapped.decision.gate_open, reason=mapped.decision.reason.value,
                      ay_status=mapped.frame.ay_corr.status.value),
            adaptation=dict(updated=self.adaptation.updated, reason=self.adaptation.reason.value,
                            update_count=self.adaptation.update_count),
            parameters=dict(source=selected.source.value, fallback_active=selected.fallback_active,
                            reason=selected.reason, cf_over_m=selected.ratios[0], cr_over_m=selected.ratios[1],
                            kus_rad_per_mps2=selected.kus_rad_per_mps2),
            driver=dict(valid=self.driver.valid, torque_nm=self.driver.driver_torque_nm,
                        hands_on=self.driver.hands_on, hands_on_state=self.driver.hands_on_state.value,
                        override=self.driver.override, reason=self.driver.reason.value,
                        blocking_input=self.driver.blocking_input),
            prerequisites=list(self.prerequisites),
        )


class OnlinePipeline:
    """One instance per serial stream; declared session/epoch changes reset.

    The state coordinator validates cadence and epoch order. Protocol errors
    raise explicitly and invalidate this instance until reset/new construction;
    ordinary missing signals return the existing per-module invalidity instead.
    M9 consumes only matching current-time/clock torque frames; it does not
    require M3 validity when its own declared components are valid.
    """

    def __init__(self, config: OnlineConfig):
        self.config = config
        self.reset()

    def reset(self):
        config = self.config
        self.state = PipelineRunner(config.state)
        self.excitation = M5ReplayAdapter(config.state.nominal, config.temporal, config.richness,
                                         allow_declared_ay_correction=config.allow_declared_ay_correction)
        self.adaptation = CorneringRLS(config.state.nominal, config.rls)
        self.derivative = CorrectedYawDerivative()
        self.driver = DriverTorqueEstimator(config.driver)
        self._clock_id = None
        self._failed = False

    def _unknown_driver(self, t, reason):
        self.driver.reset()
        return DriverTorqueResult(t, None, False, HandsOnState.UNKNOWN,
                                  TorqueReason.INVALID_FRAME, reason, True)

    def step(self, frame: OnlineFrame):
        if self._failed:
            raise ValueError("pipeline protocol failure; explicit reset required")
        if (not isinstance(frame, OnlineFrame) or not isinstance(frame.ego, EgoSample)
                or not isinstance(frame.clock_id, str) or not frame.clock_id.strip()):
            raise ValueError("typed ego frame and explicit clock_id required")
        try:
            state = self.state.step(frame.ego)
            if self._clock_id is not None and frame.clock_id != self._clock_id and state.reset is None:
                raise ValueError("clock change requires a declared session/epoch reset")
            self._clock_id = frame.clock_id
            if state.reset:
                self.excitation.reset()
                self.adaptation = CorneringRLS(self.config.state.nominal, self.config.rls)
                self.derivative.reset()
                self.driver.reset()
            correction = frame.corrected_ay
            binding_invalid = False
            if correction is not None:
                raw = frame.ego.raw.ay
                binding_valid = (isinstance(correction, DeclaredLateralCorrection)
                                 and raw is not None and raw.valid is True
                                 and _finite_number(raw.value) and correction.signal is not None
                                 and correction.correction is not None
                                 and _finite_number(correction.correction.offset)
                                 and correction.signal.source_t == raw.source_t
                                 and correction.signal.value == raw.value - correction.correction.offset)
                if not binding_valid:
                    correction = None
                    binding_invalid = True
            mapped = self.excitation.update(frame.ego, state, corrected_ay=correction)
            derivative = self.derivative.update(mapped.frame, mapped.yaw_mode)
            observation, _ = aligned_observation(mapped, derivative)
            adapted = self.adaptation.update(mapped, observation)
            selected = select_parameters(self.config.state.nominal, mapped.frame, state.estimate,
                                         adapted, gate_open=mapped.decision.gate_open)
        except ValueError:
            self._failed = True
            self.driver.reset()
            raise
        issues = list(mapped.prerequisites)
        if binding_invalid:
            issues.append("ay_declaration_binding_invalid")
        if self.config.driver_actor not in ("human", "simulated_driver"):
            driver = self._unknown_driver(frame.ego.raw.t, "driver_actor_unqualified")
        elif frame.torque is None:
            driver = self.driver.step(TorqueFrame(frame.ego.raw.t, frame.clock_id, None, None, None))
        elif (not isinstance(frame.torque, TorqueFrame) or frame.torque.t != frame.ego.raw.t
              or frame.torque.clock_id != frame.clock_id):
            driver = self._unknown_driver(frame.ego.raw.t, "torque_frame_mismatch")
        else:
            driver = self.driver.step(frame.torque)
        if not driver.valid:
            issues.append("driver_torque_unavailable:" + (driver.blocking_input or driver.reason.value))
        return OnlineResult(state, mapped, adapted, selected, driver, tuple(issues), state.reset, frame.clock_id)
