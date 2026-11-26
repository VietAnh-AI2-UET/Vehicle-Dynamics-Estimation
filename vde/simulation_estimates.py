"""Conditional simulation POINT estimates, separate from learning approval.

Unchanged force-balance EKF; no truth/files/M5/M6 dependency. Missing evidence
does not become zero. Bank-only/level/bias-stability assumptions are explicit.
"""
from collections import deque
from dataclasses import dataclass
from math import asin,atan,atan2,isfinite,radians
import numpy as np

from .backend_contract import validate_parameter_read
from .bias_removal import Signal,_signal_reason
from .force_balance_m3 import ForceBalanceM3Runtime
from .lateral_calibration import LevelPadEvidence,SensorBinding,provenance_ok


@dataclass(frozen=True)
class SimulationConfig:
    grade_tau_s: float=.5
    ax_span_s: float=3.
    ax_min_count: int=101
    max_prediction_age_s: float=3.
    stationary_std_mps2: float=.05
    source_max_age_s: float=.03
    max_grade_rad: float=radians(15.)

    def __post_init__(self):
        if any(not isfinite(v) or v<=0 for v in vars(self).values()):raise ValueError('positive simulation configuration required')
        if type(self.ax_min_count) is not int or self.ax_min_count<101:raise ValueError('distinct calibration budget required')


@dataclass(frozen=True)
class ScalarNoiseEvidence:
    binding: SensorBinding
    channel: str
    variance: float
    information_t: float
    valid_until_t: float
    temporal_model: str
    provenance: str

    def valid_at(self,binding,t,channel):
        return (self.binding==binding and self.channel==channel and self.temporal_model=='white_distinct_source_times'
            and all(isfinite(v) for v in (self.variance,self.information_t,self.valid_until_t))
            and self.variance>0 and self.information_t<=t<=self.valid_until_t and provenance_ok(self.provenance))


@dataclass(frozen=True)
class SimulationChannel:
    value: float | None
    quality: str
    reason: str
    target_t: float
    source_t: float | None=None
    information_t: float | None=None
    valid_until_t: float | None=None
    variance: float | None=None
    evidence: tuple=()

    @property
    def available(self):return self.value is not None

    def __post_init__(self):
        if not self.reason or not isfinite(self.target_t):raise ValueError('explicit reason/target required')
        if self.available:
            if (self.quality=='unavailable' or not self.evidence or any(v is None or not isfinite(v) for v in
                (self.value,self.source_t,self.information_t,self.valid_until_t,self.variance))
                or not self.information_t<=self.source_t<=self.target_t<=self.valid_until_t or self.variance<0):
                raise ValueError('point estimate needs original support, covariance, lease and evidence')
        elif self.quality!='unavailable' or self.variance is not None:
            raise ValueError('unavailable point cannot publish numeric uncertainty/placeholder')


def unavailable(t,why):return SimulationChannel(None,'unavailable',why,t)


def stationary(sample):
    r=sample.raw
    signals=(r.ego.standstill,r.ego.v,*(r.ego.wheels or ()))
    fresh=all(s is not None and s.source_t is not None and 0<=r.t-s.source_t<=.03+1e-9 for s in signals)
    return (fresh and r.ego.standstill.valid is True and r.ego.standstill.value is True
        and r.ego.v.valid is True and r.ego.v.value is not None and abs(r.ego.v.value)<.15
        and r.ego.wheels is not None and len(r.ego.wheels)==4
        and all(s.valid is True and s.value is not None and abs(s.value)<.15 for s in r.ego.wheels))


class GradeLowPass:
    def __init__(self,config):self.config=config;self.clear()
    def clear(self):self.last=self.mean=self.variance=None
    def update(self,signal,*,binding,t,noise):
        c=self.config
        if not isinstance(noise,ScalarNoiseEvidence) or not noise.valid_at(binding,t,'road_slope_pct'):
            self.clear();return unavailable(t,'road_slope_noise_evidence_unavailable')
        why=_signal_reason('road_slope',signal,t,c.source_max_age_s,self.last)
        if why is not None:
            self.clear();return unavailable(t,'road_slope:'+why.value)
        if signal.source_t<noise.information_t:
            self.clear();return unavailable(t,'road_slope_evidence_not_effective')
        theta=atan(signal.value/100.)
        if abs(theta)>c.max_grade_rad:
            self.clear();return unavailable(t,'road_slope_outside_model_domain')
        fresh=self.last is None or signal.source_t>self.last[0]
        if fresh:
            variance=noise.variance/(100.*(1.+(signal.value/100.)**2))**2
            if self.last is None:self.mean,self.variance=theta,variance
            else:
                dt=signal.source_t-self.last[0];alpha=dt/(c.grade_tau_s+dt)
                self.mean=(1.-alpha)*self.mean+alpha*theta
                self.variance=(1.-alpha)**2*self.variance+alpha**2*variance
            self.last=(signal.source_t,signal.value)
        return SimulationChannel(self.mean,'sensor_filtered' if fresh else 'sensor_held',
            'ECU_road_slope_causal_LPF;not_independent_grade_identification',t,signal.source_t,
            min(signal.source_t,noise.information_t),min(noise.valid_until_t,signal.source_t+c.source_max_age_s),
            self.variance,(noise.provenance,'ego:Road slope;percent_to_atan;distinct_source_filter'))


@dataclass(frozen=True)
class AxCalibration:
    binding: SensorBinding
    bias: float
    variance: float
    source_t: float
    information_t: float
    valid_until_t: float
    count: int
    start_t: float
    calibration_id: str
    evidence: tuple


class AxStartupCalibration:
    def __init__(self,config):self.config=config;self.reset()
    def reset(self):self.samples=deque();self.certificate=None;self.token=None;self.revoked=False
    def revoke(self):self.samples.clear();self.certificate=None;self.revoked=True
    def update(self,sample,*,binding,level,noise):
        t=sample.raw.t;s=sample.raw.ax;c=self.config
        if self.revoked:return unavailable(t,'ax_calibration_revoked')
        if self.token is not None and level!=self.token:self.samples.clear();self.certificate=None
        self.token=level
        if not isinstance(noise,ScalarNoiseEvidence) or not noise.valid_at(binding,t,'ax'):
            return unavailable(t,'ax_noise_evidence_unavailable')
        cert=self.certificate
        if cert is None:
            if (isinstance(level,LevelPadEvidence) and isinstance(s,Signal) and s.valid is True
                and s.value is not None and isfinite(s.value) and 0<=t-s.source_t<=c.source_max_age_s
                and level.supports(binding,s.source_t,t) and noise.information_t<=s.source_t and stationary(sample)):
                if not self.samples or s.source_t>self.samples[-1][0]:self.samples.append((s.source_t,s.value))
                if (len(self.samples)>=c.ax_min_count and self.samples[-1][0]-self.samples[0][0]>=c.ax_span_s-1e-9):
                    values=np.array([v for _,v in self.samples]);center=float(np.mean(values))
                    if abs(center)<1. and np.median(abs(values-np.median(values)))<.1:
                        cert=AxCalibration(binding,center,noise.variance/len(values)+.003**2,s.source_t,
                            min(level.information_t,noise.information_t),min(level.bias_valid_until_t,noise.valid_until_t),
                            len(values),self.samples[0][0],level.evidence_id+':ax-distinct-mean',
                            (level.provenance,noise.provenance,'declared-level-standstill-ax-calibration;finite-bias-stability'))
                        self.certificate=cert
            if cert is None:return unavailable(t,'ax_calibration_collecting_or_level_evidence_missing')
        if cert.binding!=binding or t>cert.valid_until_t:return unavailable(t,'ax_calibration_expired_or_identity_changed')
        return SimulationChannel(cert.bias,'calibrated','fixed_startup_bias;not_general_online_drift_tracking',t,
            cert.source_t,cert.information_t,cert.valid_until_t,cert.variance,cert.evidence)


def correction_moments(raw_value,state,covariance,noise_cross,ay_variance):
    """No covariance cap changes. Merely expose a conditional point and full C."""
    x=np.asarray(state);p=np.asarray(covariance);cross=np.asarray(noise_cross)
    if x.shape!=(6,) or p.shape!=(6,6) or cross.shape!=(6,):return None
    cc=np.array([[ay_variance,cross[3],cross[4]],
                 [cross[3],p[3,3],p[3,4]],[cross[4],p[4,3],p[4,4]]])
    if not np.isfinite(cc).all() or np.linalg.eigvalsh(cc)[0]<-1e-10:return None
    w=np.array([1.,-1.,-1.]);v=float(w@cc@w)
    if v< -1e-10:return None
    return float(raw_value-(x[3]+x[4])),max(0.,v),tuple(map(tuple,cc))


@dataclass(frozen=True)
class SimulationResult:
    frame_id: object
    m3_epoch: int
    clock_id: str
    coordinate_contract: str
    t: float
    vy: SimulationChannel
    beta: SimulationChannel
    yaw: SimulationChannel
    bank: SimulationChannel
    grade: SimulationChannel
    gravity: SimulationChannel
    yaw_bias: SimulationChannel
    ax_bias: SimulationChannel
    ay_bias: SimulationChannel
    ay_corr: SimulationChannel
    correction_covariance: tuple | None
    calibration_id: str | None
    ax_calibration: AxCalibration | None
    native: object
    parameter_version: int
    assumptions: tuple
    m6_locked: bool=True
    learning_allowed: bool=False


class SimulationStateBackend:
    def __init__(self,settings,startup_noise,*,config=SimulationConfig(),owner='M6.nominal_only'):
        self.settings,self.config,self.owner=settings,config,owner
        self.force=ForceBalanceM3Runtime(settings,startup_noise)
        self.grade=GradeLowPass(config);self.ax=AxStartupCalibration(config)
        self.identity=None;self.last_gravity=None;self.calibration_id=None

    def revoke_calibration(self,reason):
        self.force.revoke_calibration(reason);self.ax.revoke();self.last_gravity=None

    def step(self,sample,*,road_slope,clock_id,parameters,ax_noise,slope_noise,**evidence):
        raw=sample.raw;t=raw.t;c=self.config;p=self.settings.nominal
        validate_parameter_read(parameters,sample,clock_id,self.owner,p)
        if parameters.version!=0 or parameters.ratios!=(p.cf_n_per_rad/p.mass_kg,p.cr_n_per_rad/p.mass_kg):
            raise ValueError('simulation verification keeps M6 locked at nominal version0')
        binding=SensorBinding.from_sample(sample,clock_id)
        physical=(binding.session_id,binding.sensor_epoch,binding.clock_id,binding.coordinate_contract)
        identity=physical+(sample.m3_epoch,)
        if self.identity!=identity:
            self.grade.clear();self.last_gravity=None
            if self.identity is None or self.identity[:4]!=physical:self.ax.reset()
            self.identity=identity
        base=self.force.step(sample,clock_id=clock_id,**evidence)
        if base.state is None and base.reason!='stopped_low_speed_or_unavailable':self.last_gravity=None
        grade=self.grade.update(road_slope,binding=binding,t=t,noise=slope_noise)
        ax=self.ax.update(sample,binding=binding,level=evidence.get('level_evidence'),noise=ax_noise)
        bad=lambda why:unavailable(t,why)
        vy=beta=yaw=bank=gravity=br=bay=ay=bad(base.reason);cc=None
        if base.calibration_id!=self.calibration_id:self.last_gravity=None;self.calibration_id=base.calibration_id
        hard_protocol=base.reason in ('protocol_reset_required','m3_epoch_must_advance')
        if hard_protocol:
            self.grade.clear();self.last_gravity=None;self.ax.revoke()
            grade=ax=bad(base.reason)
        if (not hard_protocol and base.calibration_id and base.ay_bias is not None and base.gyro_bias is not None
                and base.valid_until_t is not None and t<=base.valid_until_t):
            lease=base.valid_until_t;prov=base.provenance+('simulation-point-estimate;not-approved-for-learning',)
            pbay=3*self.force.config.ay_bias_prior_sigma**2
            pbr=3*self.force.config.gyro_bias_prior_sigma**2
            def ch(value,quality,reason,source,info,var,until=lease):
                return SimulationChannel(float(value),quality,reason,t,source,info,until,float(var),prov)
            bay=ch(base.ay_bias.value,'calibrated','finite_lifetime_constant_bias_prior',base.ay_bias.source_t,base.calibration_information_t,pbay)
            br=ch(base.gyro_bias.value,'calibrated','finite_lifetime_constant_bias_prior',base.gyro_bias.source_t,
                  min(base.gyro_bias.source_t,base.calibration_information_t),pbr)
            imu=evidence['imu_noise']
            if base.state is not None and base.covariance is not None:
                x,P=base.state,base.covariance
                moments=correction_moments(raw.ay.value,x,P,base.raw_ay_noise_cross_state,imu.ay_variance)
                if moments is not None and abs(x[3])<9.81:
                    info=base.information_t if base.information_t is not None else base.calibration_support_end_t
                    quality='model_estimate' if base.model_reason=='forecast_model_supported' else 'degraded_model'
                    why=base.reason+';conditional_on_nominal_rear_inertia_and_bank_only_projection'
                    vy_quality=quality if P[0][0]<=self.settings.ekf.variance_caps[0] else 'degraded_uncertainty'
                    yaw_quality=quality if P[1][1]<=self.settings.ekf.variance_caps[1] else 'degraded_uncertainty'
                    vy=ch(x[0],vy_quality,why,info,min(info,base.calibration_information_t),P[0][0])
                    yaw=ch(x[1],yaw_quality,why,info,min(info,base.calibration_information_t),P[1][1])
                    beta=ch(atan2(x[0],raw.ego.v.value),vy_quality,why,info,min(info,base.calibration_information_t),
                        P[0][0]*(raw.ego.v.value/(raw.ego.v.value**2+x[0]**2))**2)
                    gquality=quality if P[3][3]<=.15**2 else 'degraded_uncertainty'
                    gravity=ch(x[3],gquality,why,info,min(info,base.calibration_information_t),P[3][3])
                    bank=ch(asin(x[3]/9.81),gquality,why,info,min(info,base.calibration_information_t),P[3][3]/(9.81**2-x[3]**2))
                    value,variance,cc=moments
                    ay=ch(value,quality if variance<=.15**2 else 'degraded_uncertainty',why,
                        raw.ay.source_t,min(base.calibration_information_t,raw.ay.source_t),variance,
                        min(lease,raw.ay.source_t+c.source_max_age_s))
                    self.last_gravity=(gravity,t,cc,raw.ay.source_t)
            elif base.reason=='stopped_low_speed_or_unavailable' and raw.ay.source_t>base.calibration_support_end_t:
                if stationary(sample) and abs(raw.ego.r.value-br.value)<.01:
                    gy=raw.ay.value-bay.value;R=imu.ay_variance;s2=c.stationary_std_mps2**2
                    if abs(gy)<9.81:
                        # gy = rawAY - bay - a_kin; stationary a_kin has finite variance.
                        cc=((R,R,0.),(R,R+pbay+s2,-pbay),(0.,-pbay,pbay))
                        gravity=ch(gy,'stationary_model','declared_stationary_kinematic_constraint',raw.ay.source_t,
                            min(raw.ay.source_t,base.calibration_information_t),R+pbay+s2)
                        bank=ch(asin(gy/9.81),'stationary_model',gravity.reason,gravity.source_t,gravity.information_t,
                            gravity.variance/(9.81**2-gy**2))
                        # This zero follows from the stationary constraint, never missing correction.
                        ay=ch(raw.ay.value-bay.value-gy,'stationary_model',gravity.reason,raw.ay.source_t,
                            gravity.information_t,s2,min(lease,raw.ay.source_t+c.source_max_age_s))
                        self.last_gravity=(gravity,t,cc,raw.ay.source_t)
                elif self.last_gravity is not None:
                    previous,origin,oldcc,oldsource=self.last_gravity;age=t-origin
                    if 0<=age<=c.max_prediction_age_s and t<=previous.valid_until_t:
                        var=previous.variance+self.force.config.gravity_process_density*age
                        same=raw.ay.source_t==oldsource
                        cc=((imu.ay_variance,oldcc[0][1] if same else 0.,oldcc[0][2] if same else 0.),
                            (oldcc[1][0] if same else 0.,var,oldcc[1][2]),
                            (oldcc[2][0] if same else 0.,oldcc[2][1],pbay))
                        until=min(lease,previous.valid_until_t,origin+c.max_prediction_age_s)
                        gravity=ch(previous.value,'prediction_only','bounded_low_speed_gravity_random_walk',
                            previous.source_t,previous.information_t,var,until)
                        bank=ch(asin(previous.value/9.81),'prediction_only',gravity.reason,gravity.source_t,gravity.information_t,
                            var/(9.81**2-previous.value**2),until)
                        w=np.array([1.,-1.,-1.]);variance=float(w@np.asarray(cc)@w)
                        if variance>=-1e-10 and np.linalg.eigvalsh(cc)[0]>=-1e-10:
                            ay=ch(raw.ay.value-bay.value-gravity.value,'prediction_only',gravity.reason,raw.ay.source_t,
                                min(raw.ay.source_t,gravity.information_t),max(0.,variance),
                                min(until,raw.ay.source_t+c.source_max_age_s))
                        else:cc=None;gravity=bank=bad('prediction_joint_covariance_invalid')
        return SimulationResult(raw.frame_id,sample.m3_epoch,clock_id,raw.coordinate_contract,t,
            vy,beta,yaw,bank,grade,gravity,br,ax,bay,ay,cc,base.calibration_id,self.ax.certificate,base,
            parameters.version,('declared_level_startup','finite_constant_bias','documented_bank_only_IMU',
                'nominal_Cr_Iz','ECU_grade_sensor','conditional_uncertainty_not_calibrated_confidence'))
