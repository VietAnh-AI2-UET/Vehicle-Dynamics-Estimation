"""Prepared UI contract only: no app import, deployment or parameter writer."""
from dataclasses import asdict
from math import degrees

from .simulation_estimates import SimulationResult


FIELDS=dict(vy='vy_mps',beta='beta_rad',yaw='yaw_rate_radps',bank='bank_rad',grade='grade_rad',
            yaw_bias='yaw_bias_radps',ax_bias='ax_bias_mps2',ay_bias='ay_bias_mps2',ay_corr='ay_corr_mps2',gravity='gravity_mps2')


def to_ui_packet(result,parameters):
    if (not isinstance(result,SimulationResult) or not result.m6_locked or result.learning_allowed
        or result.parameter_version!=0 or parameters.version!=0 or parameters.owner!='M6.nominal_only'
        or parameters.m3_epoch!=result.m3_epoch or parameters.clock_id!=result.clock_id
        or parameters.frame_id.session_id!=result.frame_id.session_id
        or parameters.frame_id.sensor_epoch!=result.frame_id.sensor_epoch
        or parameters.effective_cycle>result.frame_id.cycle_id
        or not parameters.information_t<=result.t<=parameters.valid_until_t):
        raise ValueError('read-only simulation UI identity/time/parameter lock mismatch')
    state={key:getattr(result,name).value for name,key in FIELDS.items()}
    quality={key:dict(available=ch.available,quality=ch.quality,reason=ch.reason,target_t=ch.target_t,
        source_t=ch.source_t,information_t=ch.information_t,valid_until_t=ch.valid_until_t,
        variance=ch.variance,evidence=ch.evidence,approved_for_learning=False)
        for name,key in FIELDS.items() for ch in (getattr(result,name),)}
    return dict(schema='VDE_MEMBER_B_SIMULATION_UI_V1',frame_id=asdict(result.frame_id),
        m3_epoch=result.m3_epoch,clock_id=result.clock_id,coordinate_contract=result.coordinate_contract,t=result.t,
        state=state,quality=quality,native_state_qualified=result.native.valid,
        native_reason=result.native.reason,calibration_id=result.calibration_id,
        ax_calibration=asdict(result.ax_calibration) if result.ax_calibration else None,
        correction_covariance=result.correction_covariance,assumptions=result.assumptions,
        adaptation=dict(locked=True,updated=False,update_count=0,reason='simulation_verification_M6_locked'),
        parameters=dict(owner=parameters.owner,version=0,cf_over_m=parameters.ratios[0],
            cr_over_m=parameters.ratios[1],iz_over_m=parameters.rho_m2,effective_cycle=parameters.effective_cycle),
        learning_allowed=False,scope='conditional_model_point_estimates;prepared_adapter_not_develop_UI')


def state_rows(packet):
    if (packet.get('schema')!='VDE_MEMBER_B_SIMULATION_UI_V1' or packet.get('learning_allowed') is not False
        or packet.get('adaptation',{}).get('locked') is not True
        or packet.get('adaptation',{}).get('update_count')!=0 or packet.get('parameters',{}).get('version')!=0):
        raise ValueError('simulation UI schema/learning lock required')
    rows=[]
    for label,key,angular in (('φ_b','bank_rad',True),('θ_g','grade_rad',True),
            ('b_ax','ax_bias_mps2',False),('b_ay','ay_bias_mps2',False),('a_y,corr','ay_corr_mps2',False)):
        q=packet['quality'][key];value=packet['state'][key]
        rows.append(dict(Parameter=label,Estimate=degrees(value) if angular and value is not None else value,
            Unit='deg' if angular else 'm/s²',Quality=q['quality'],Reason=q['reason'],
            SourceTime=q['source_t'],TargetTime=q['target_t'],ValidUntil=q['valid_until_t'],
            LearningAllowed=False))
    return rows
