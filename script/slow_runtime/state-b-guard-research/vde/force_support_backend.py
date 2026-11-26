"""Source-aware force guard plus a SEPARATE historical ay correction lane."""
from dataclasses import dataclass,replace

from .backend_contract import unknown
from .correction_delivery import CorrectionCandidate,LagCorrectionValidator,SourceAwareRoadGuard
from .force_state_guard import GuardedForceBackend,ForceGuardConfig


@dataclass(frozen=True)
class DeliveryConfig:
    lag_s: float=1.
    min_road_sources: int=30


@dataclass(frozen=True)
class CorrectionSupportFrame:
    estimate: object
    guarded: object
    historical: object | None
    discarded: tuple
    road_source_count: int
    road_source_span_s: float | None


class SourceSupportedForceBackend(GuardedForceBackend):
    def __init__(self,settings,startup_noise,*,owner='M6.nominal_only',config=ForceGuardConfig(median_span_s=.15),delivery=DeliveryConfig()):
        self.delivery=delivery
        super().__init__(settings,startup_noise,owner=owner,config=config)
        self.validator=LagCorrectionValidator(delivery.lag_s)

    def clear_guard(self):
        super().clear_guard()
        self.road=SourceAwareRoadGuard(self.config,self.delivery.min_road_sources)

    def revoke_calibration(self,reason):
        super().revoke_calibration(reason)
        # Keep target records as explicit invalids, not silently reused packets.
        self.validator.invalidate_pending('calibration_revoked_during_validation')

    def step(self,sample,*,clock_id,parameters,**evidence):
        out=super().step(sample,clock_id=clock_id,parameters=parameters,**evidence)
        base=out.base;raw=sample.raw;e=out.estimate
        eligible=(base.valid and base.corrected_ay is not None and out.closure_reason=='longitudinal_closure_supported'
            and base.corrected_ay_variance<=self.config.max_correction_std**2)
        lease=min(base.valid_until_t,evidence['longitudinal'].valid_until_t,self.ax_certificate.valid_until_t,
            self.startup_noise.valid_until_t,parameters.valid_until_t) if eligible else None
        candidate=CorrectionCandidate(raw.frame_id,sample.m3_epoch,clock_id,raw.t,raw.ay.source_t,
            base.corrected_ay.signal.value if eligible else None,base.corrected_ay_variance if eligible else None,
            base.correction_joint_covariance if eligible else None,
            base.corrected_ay.correction.information_t if eligible else None,
            base.information_t if eligible else None,
            base.information_t+self.settings.ekf.information_max_age_s if eligible else None,
            lease,parameters.version,e.ay_bias.evidence if eligible else (),
            'target_conditional_candidate' if eligible else out.guard_reason if out.guard_reason!='force_state_guard_tracking' else 'target_correction_uncertainty_unqualified',
            calibration_id=base.calibration_id if eligible else None)
        release_ok=(eligible and e.vy.valid and out.road_reason=='road_temporally_quiet_conditional')
        hard_invalid=(base.state is None or out.guard_reason in ('longitudinal_guard_evidence_unavailable',
            'speed_guard_noise_evidence_unavailable','ax_guard_calibration_unavailable')
            or out.closure_reason in ('closure_input_unavailable','closure_evidence_not_effective','closure_calibration_reuse'))
        packet,dropped=self.validator.push(candidate,release_ok=release_ok,
            release_reason=out.guard_reason if out.guard_reason!='force_state_guard_tracking' else 'validation_uncertainty_unqualified',
            validation_end_t=base.information_t,release_until_t=e.vy.valid_until_t,
            alarm_t=out.detected_t,hard_invalid=hard_invalid)
        current_unknown=unknown('current_bank_continuity_evidence_unavailable;historical_packet_is_separate')
        current=replace(e,ay_corr=current_unknown,bank=current_unknown,gravity=current_unknown,
            backend='force_source_support',uncertainty_scope=e.uncertainty_scope+';ay_corr_historical_lane_only')
        span=self.road.raw[-1][0]-self.road.raw[0][0] if self.road.raw else None
        return CorrectionSupportFrame(current,out,packet,dropped,len(self.road.raw),span)
