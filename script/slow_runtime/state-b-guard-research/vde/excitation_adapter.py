"""Opt-in Member B replay composition; no GT access or default ay correction.

M2/M3 input/output types and feedback scheduling are unchanged. Only the outer
adapter result.decision.gate_open authorizes an update. A supplied ay correction
requires explicit opt-in and a same-frame provenance declaration.
"""

from dataclasses import dataclass, replace

from .state_pipeline import EgoSample, PipelineOutcome, PipelineRunner
from .bias_feedback import CorrectionMode, CorrectionSchema, FeedbackReason, FrameId
from .bias_removal import Signal, _finite_number
from .excitation_gate import Correction, ExcitationFrame, GateInput, InputStatus, M3Validity
from .excitation_richness import InformationRichnessGate, LateralVelocity, NominalGeometry, RichnessResult
from .state_estimator import NominalVehicleParameters


@dataclass(frozen=True)
class DeclaredLateralCorrection:
    """Independent FR-C4 declaration; never inferred from raw ay.

    approved offset includes BOTH bank gravity and accelerometer bias removal.
    source_t is original sample time; correction.information_t is evidence time.
    provenance names the upstream correction producer, never a reference column.
    """

    frame_id: FrameId
    m3_epoch: int
    coordinate_contract: str
    signal: Signal
    correction: Correction
    provenance: str


@dataclass(frozen=True)
class AdapterResult:
    decision: RichnessResult
    frame: ExcitationFrame
    vy: LateralVelocity | None
    prerequisites: tuple[str, ...]
    yaw_mode: CorrectionMode
    yaw_expiry_reason: FeedbackReason | None
    ay_provenance: str | None


class M5ReplayAdapter:
    def __init__(self, nominal: NominalVehicleParameters, temporal, richness, *,
                 allow_declared_ay_correction=False):
        if not isinstance(nominal, NominalVehicleParameters):
            raise ValueError("validated NominalVehicleParameters required")
        self._nominal = nominal
        self._allow_declared_ay = allow_declared_ay_correction
        self.geometry = NominalGeometry(nominal.lf_m, nominal.lr_m,
                                        nominal.inertia_kgm2/nominal.mass_kg)
        self._gate = InformationRichnessGate(temporal, self.geometry, richness)

    def reset(self):
        self._gate.reset()

    def update(self, sample: EgoSample, outcome: PipelineOutcome, *,
               corrected_ay: DeclaredLateralCorrection | None = None):
        raw, applied = sample.raw, outcome.correction
        issues = []
        same = (applied.frame_id == raw.frame_id and applied.t == raw.t
                and applied.m3_epoch == sample.m3_epoch
                and applied.coordinate_contract == raw.coordinate_contract
                and applied.schema is CorrectionSchema.WITH_OFFSET_SI_V1)
        if not same:
            issues.append("outcome_frame_mismatch")
        speed = raw.ego.v
        if not same and speed is not None:
            speed = replace(speed, valid=False)
        wheel = sample.steering_wheel_angle
        road = None if wheel is None else Signal(
            wheel.value/self._nominal.steering_ratio if _finite_number(wheel.value) else wheel.value,
            wheel.valid, wheel.source_t)
        axis = applied.r
        yaw_raw = axis.raw
        selected = axis.selected
        approved = (same and yaw_raw == raw.ego.r and axis.sample_valid is True
                    and axis.estimate_approved is True and axis.correction_applied is True
                    and axis.mode in (CorrectionMode.INITIAL, CorrectionMode.INITIAL_FALLBACK,
                                      CorrectionMode.M3, CorrectionMode.HOLD_M3)
                    and selected is not None and selected.valid is True and selected.observable is True
                    and _finite_number(selected.information_t) and _finite_number(axis.applied_offset)
                    and _finite_number(selected.value) and selected.value == axis.applied_offset
                    and _finite_number(axis.corrected_value) and yaw_raw is not None
                    and _finite_number(yaw_raw.value)
                    and axis.corrected_value == yaw_raw.value-axis.applied_offset)
        correction = (Correction(True, axis.applied_offset, selected.information_t) if approved else None)
        if correction is None:
            issues.append("yaw_correction_unavailable")
        yaw = Signal(axis.corrected_value, same and axis.sample_valid is True,
                     yaw_raw.source_t if yaw_raw else None)

        # The checked-out M2/M3 ay fields are pass-through, regardless of name.
        ay = GateInput(raw.ay, InputStatus.RAW)
        provenance = None
        if corrected_ay is not None:
            valid_declaration = (
                self._allow_declared_ay is True and isinstance(corrected_ay, DeclaredLateralCorrection)
                and corrected_ay.frame_id == raw.frame_id
                and type(corrected_ay.m3_epoch) is int and corrected_ay.m3_epoch == sample.m3_epoch
                and corrected_ay.coordinate_contract == raw.coordinate_contract
                and isinstance(corrected_ay.provenance, str) and bool(corrected_ay.provenance.strip())
                and not any(token in corrected_ay.provenance.lower() for token in ("truth", "reference", "gt:")))
            if valid_declaration:
                ay = GateInput(corrected_ay.signal, InputStatus.BANK_AND_BIAS_REMOVED, corrected_ay.correction)
                provenance = corrected_ay.provenance
            else:
                issues.append("ay_declaration_rejected")
        if provenance is None or ay.correction is None or ay.correction.approved is not True:
            issues.append("fr_c4_ay_correction_unavailable")

        estimate = outcome.estimate
        m3 = vy = None
        estimate_same = (same and estimate is not None and estimate.frame_id == raw.frame_id
                         and estimate.t == raw.t and estimate.feedback.m3_epoch == sample.m3_epoch)
        if estimate_same:
            m3 = M3Validity(estimate.frame_id, sample.m3_epoch, estimate.t, estimate.health,
                            estimate.lateral_valid, estimate.yaw_bias_valid)
            # information_t is the latest ACCEPTED gyro observation, not state_t.
            if (estimate.lateral_valid is True and _finite_number(estimate.vy_mps)
                    and _finite_number(estimate.information_t)):
                vy = LateralVelocity(raw.frame_id, sample.m3_epoch,
                                     Signal(estimate.vy_mps, True, estimate.information_t))
        else:
            issues.append("m3_output_unavailable_or_mismatched")
        if vy is None:
            issues.append("vy_evidence_unavailable")
        frame = ExcitationFrame(raw.frame_id, sample.m3_epoch, raw.t,
                                GateInput(speed, InputStatus.NORMALIZED),
                                GateInput(road, InputStatus.NORMALIZED),
                                GateInput(yaw, InputStatus.YAW_BIAS_REMOVED, correction), ay, m3)
        decision = self._gate.update(frame, vy)
        return AdapterResult(decision, frame, vy, tuple(issues), axis.mode,
                             axis.expiry_reason, provenance)


@dataclass(frozen=True)
class M5ReplayOutcome:
    pipeline: PipelineOutcome
    m5: AdapterResult


class M5ReplayRunner:
    """Opt-in harness: one unchanged pipeline step, then one M5 update.

    No M5 callback into M2/M3; staged feedback remains for later cycles.
    Pipeline structural exceptions still propagate. No fabricated outcome is
    sent to M5 when PipelineRunner cannot produce a cycle outcome.
    """

    def __init__(self, settings, temporal, richness, *, allow_declared_ay_correction=False):
        self.pipeline = PipelineRunner(settings)
        self.adapter = M5ReplayAdapter(settings.nominal, temporal, richness,
                                       allow_declared_ay_correction=allow_declared_ay_correction)

    def step(self, sample, *, deliver_feedback=True, corrected_ay=None):
        try:
            outcome = self.pipeline.step(sample, deliver_feedback=deliver_feedback)
        except ValueError:
            self.adapter.reset()
            raise
        return M5ReplayOutcome(outcome, self.adapter.update(sample, outcome, corrected_ay=corrected_ay))
