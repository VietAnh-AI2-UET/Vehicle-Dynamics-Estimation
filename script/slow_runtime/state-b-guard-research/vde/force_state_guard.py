"""Causal force-balance output guard, without learning or measurement fusion.

Longitudinal weak kinematics is a consistency witness. A passing witness is
NOT independent confirmation of Cr/Iz/bank, and overlapping windows are not
iid tests. All state means/covariance stay those of the original force filter.
"""
from collections import deque
from dataclasses import dataclass
from math import atan2,radians,sqrt
from statistics import median

import numpy as np

from .backend_contract import BackendEstimate,EstimateChannel,unknown,validate_parameter_read
from .bias_removal import Signal,_finite_number,_signal_reason
from .force_balance_m3 import ForceBalanceM3Runtime
from .lateral_calibration import SensorBinding,provenance_ok
from .state_b_robustness import StartupNoiseContract


@dataclass(frozen=True)
class LongitudinalGuardEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    flat_grade_pitch_confirmed: bool
    ax_variance: float
    temporal_model: str
    bias_stability_bound_mps2: float
    provenance: str

    def valid_at(self,binding,t):
        return (binding==self.binding and self.flat_grade_pitch_confirmed is True
            and all(_finite_number(v) for v in (self.information_t,self.valid_until_t,self.ax_variance,self.bias_stability_bound_mps2))
            and self.information_t<=t<=self.valid_until_t and self.ax_variance>0
            and 0<=self.bias_stability_bound_mps2<=.02
            and self.temporal_model=='white_distinct_source_times' and provenance_ok(self.provenance))


@dataclass(frozen=True)
class AxGuardCertificate:
    binding: SensorBinding
    bias: float
    variance: float
    information_t: float
    support_start_t: float
    support_end_t: float
    valid_until_t: float
    source_count: int
    provenance: str


@dataclass(frozen=True)
class ForceGuardConfig:
    median_span_s: float=.25
    variation_span_s: float=1.
    gravity_variation_limit: float=.15
    quiet_span_s: float=.75
    cooldown_s: float=.5
    weak_span_s: float=3.
    weak_sigma_margin: float=3.
    weak_discretization_bound: float=.001
    weak_stride_cycles: int=10
    ax_calibration_count: int=401
    ax_calibration_min_count: int=101
    ax_calibration_span_s: float=4.
    max_correction_std: float=.15

    def __post_init__(self):
        for key,value in vars(self).items():
            if not _finite_number(value) or value<=0:raise ValueError('positive finite guard configuration required')
        if type(self.ax_calibration_count) is not int or self.ax_calibration_count<101:
            raise ValueError('at least 101 distinct ax calibration sources required')
        if type(self.ax_calibration_min_count) is not int or not 101<=self.ax_calibration_min_count<=self.ax_calibration_count:
            raise ValueError('explicit minimum distinct-source count required')
        if type(self.weak_stride_cycles) is not int or self.weak_stride_cycles>10:
            raise ValueError('explicit bounded evaluation cadence required')


def weak_coefficients(times):
    """Parabolic test function with zero endpoints; exact source grid, no interpolation."""
    times=np.asarray(times,dtype=float);s=times-times[0];span=s[-1]
    if span<=0 or not np.allclose(np.diff(s),.01,atol=1e-9,rtol=0):
        raise ValueError('weak identity requires original monotonic 10ms frames')
    quadrature=np.full(len(s),.01);quadrature[[0,-1]]*=.5
    w=6*s*(span-s)/span**3;derivative=6*(span-2*s)/span**3
    norm=float(w@quadrature)
    return w*quadrature/norm,derivative*quadrature/norm


def grouped_noise_std(weights,source_times,sigma):
    """Held values share ONE noise draw; never count frame repeats as new samples."""
    grouped={}
    for weight,t in zip(weights,source_times):grouped[t]=grouped.get(t,0.)+float(weight)
    return sigma*sqrt(sum(w*w for w in grouped.values()))


class TemporalGravityGuard:
    def __init__(self,config):self.c=config;self.clear()
    def clear(self):
        self.raw=deque();self.smooth=deque();self.last_source=None
        self.last_suspect=None;self.detected_t=None
    def update(self,t,source,gravity):
        c=self.c
        if source is None or source>t or t-source>.05+1e-9:
            self.clear();return False,'road_information_unavailable',None
        if self.last_source is not None and source<self.last_source:
            self.clear();return False,'road_information_regressed',None
        if self.last_source is None or source>self.last_source:
            self.raw.append((source,gravity))
            while self.raw and source-self.raw[0][0]>c.median_span_s+1e-9:self.raw.popleft()
            self.smooth.append((source,median(v[1] for v in self.raw)));self.last_source=source
        while self.smooth and source-self.smooth[0][0]>c.variation_span_s+1e-9:self.smooth.popleft()
        variation=max(v[1] for v in self.smooth)-min(v[1] for v in self.smooth)
        if variation>c.gravity_variation_limit:
            if self.last_suspect is None or t-self.last_suspect>c.cooldown_s:self.detected_t=t
            self.last_suspect=t
            return False,'road_or_model_variation_suspected',variation
        if self.last_suspect is not None and t-self.last_suspect<c.cooldown_s:
            return False,'road_or_model_cooldown',variation
        if self.smooth[-1][0]-self.smooth[0][0]<c.quiet_span_s-1e-9:
            return False,'road_quiet_support_pending',variation
        return True,'road_temporally_quiet_conditional',variation


@dataclass(frozen=True)
class GuardFrame:
    estimate: BackendEstimate
    base: object
    guard_reason: str
    road_reason: str
    closure_reason: str
    closure_residual: float | None
    closure_budget: float | None
    closure_support: tuple | None
    road_variation: float | None
    detected_t: float | None
    ax_certificate: AxGuardCertificate | None


class GuardedForceBackend:
    def __init__(self,settings,startup_noise,*,owner='M6.nominal_only',config=ForceGuardConfig()):
        if not isinstance(startup_noise,StartupNoiseContract):raise ValueError('explicit speed-noise contract required')
        self.settings,self.startup_noise,self.owner,self.config=settings,startup_noise,owner,config
        self.force=ForceBalanceM3Runtime(settings,startup_noise)
        self.binding=self.token=None;self.ax_certificate=None;self.ax_window=deque(maxlen=config.ax_calibration_count)
        self.clear_guard()

    def clear_guard(self):
        self.road=TemporalGravityGuard(self.config);self.weak=deque();self.sources={}
        self.closure=None;self.last_closure_cycle=None

    def revoke_calibration(self,reason):
        self.force.revoke_calibration(reason);self.ax_certificate=None;self.ax_window.clear();self.clear_guard()

    def _calibrate_ax(self,sample,pad,longitudinal):
        if self.ax_certificate is not None:return
        r=sample.raw;s=r.ax;count=self.config.ax_calibration_count
        if (pad is not None and isinstance(s,Signal) and s.valid is True and _finite_number(s.value)
            and pad.supports(self.binding,s.source_t,r.t) and longitudinal.information_t<=s.source_t
            and r.ego.standstill.valid is True and r.ego.standstill.value is True
            and r.ego.v.valid is True and abs(r.ego.v.value)<.15
            and r.ego.wheels is not None and len(r.ego.wheels)==4
            and all(w.valid is True and _finite_number(w.value) and abs(w.value)<.15 for w in r.ego.wheels)):
            if not self.ax_window or s.source_t>self.ax_window[-1][0]:self.ax_window.append((s.source_t,s.value))
            if (len(self.ax_window)>=self.config.ax_calibration_min_count
                and self.ax_window[-1][0]-self.ax_window[0][0]>=self.config.ax_calibration_span_s-1e-9):
                count=len(self.ax_window);values=[v[1] for v in self.ax_window];value=sum(values)/count
                if abs(value)<1. and median(abs(v-median(values)) for v in values)<.1:
                    self.ax_certificate=AxGuardCertificate(self.binding,value,longitudinal.ax_variance/count,
                        max(pad.information_t,longitudinal.information_t),self.ax_window[0][0],self.ax_window[-1][0],
                        min(pad.bias_valid_until_t,longitudinal.valid_until_t),count,
                        pad.provenance+';'+longitudinal.provenance+';distinct-level-ax-mean')

    def _closure(self,sample,base,evidence,imu):
        raw=sample.raw;c=self.config;cert=self.ax_certificate
        for key,signal in (('ax',raw.ax),('speed',raw.ego.v),('r',raw.ego.r)):
            if _signal_reason(key,signal,raw.t,self.settings.ekf.control_max_age_s,self.sources.get(key)) is not None:
                self.clear_guard();return False,'closure_input_unavailable'
            if signal.source_t<max(cert.information_t,evidence.information_t) or raw.t>cert.valid_until_t:
                self.clear_guard();return False,'closure_evidence_not_effective'
            self.sources[key]=(signal.source_t,signal.value)
        if raw.ax.source_t<=cert.support_end_t:
            self.clear_guard();return False,'closure_calibration_reuse'
        self.weak.append((raw.t,raw.ax.value,raw.ax.source_t,raw.ego.v.value,raw.ego.v.source_t,
                          raw.ego.r.value-base.state[2],base.state[0],base.covariance[0][0],base.covariance[2][2]))
        while self.weak and raw.t-self.weak[0][0]>c.weak_span_s+1e-9:self.weak.popleft()
        if self.weak[-1][0]-self.weak[0][0]<c.weak_span_s-1e-9:
            self.closure=None;return False,'closure_support_pending'
        if self.last_closure_cycle is None or raw.frame_id.cycle_id-self.last_closure_cycle>=c.weak_stride_cycles:
            data=np.asarray(self.weak);a,b=weak_coefficients(data[:,0])
            residual=float(a@(data[:,1]-cert.bias+data[:,5]*data[:,6])+b@data[:,3])
            sax=grouped_noise_std(a,data[:,2],sqrt(evidence.ax_variance))
            sv=grouped_noise_std(b,data[:,4],self.startup_noise.speed_sigma_mps)
            # Standstill calibration and current ax draws have disjoint support.
            # State and held speed/gyro may share noise: Minkowski, no iid fusion.
            state_margin=float(a@(np.abs(data[:,5])*np.sqrt(data[:,7])
                +np.abs(data[:,6])*(np.sqrt(data[:,8])+sqrt(imu.gyro_variance))
                +np.sqrt(data[:,7])*(np.sqrt(data[:,8])+sqrt(imu.gyro_variance))))
            sigma=sqrt(sax*sax+cert.variance)+sv+state_margin
            budget=c.weak_sigma_margin*sigma+evidence.bias_stability_bound_mps2+c.weak_discretization_bound
            self.closure=(residual,budget,(float(data[0,0]),float(data[-1,0])))
            self.last_closure_cycle=raw.frame_id.cycle_id
        return abs(self.closure[0])<=self.closure[1],('longitudinal_closure_supported' if abs(self.closure[0])<=self.closure[1] else 'longitudinal_model_inconsistent')

    def step(self,sample,*,clock_id,parameters,level_evidence=None,imu_noise=None,projection=None,rear_model=None,longitudinal=None):
        raw=sample.raw;p=self.settings.nominal
        validate_parameter_read(parameters,sample,clock_id,self.owner,p)
        if parameters.version!=0 or parameters.ratios!=(p.cf_n_per_rad/p.mass_kg,p.cr_n_per_rad/p.mass_kg):
            raise ValueError('guard milestone uses read-only nominal parameters; M5-M6 not connected')
        binding=SensorBinding.from_sample(sample,clock_id)
        token=(binding,sample.m3_epoch,level_evidence,imu_noise,projection,rear_model,longitudinal)
        if binding!=self.binding:
            self.binding=binding;self.ax_certificate=None;self.ax_window.clear();self.clear_guard()
        if self.token is not None and token!=self.token:self.clear_guard()
        self.token=token
        base=self.force.step(sample,clock_id=clock_id,level_evidence=level_evidence,imu_noise=imu_noise,projection=projection,rear_model=rear_model)
        channels=[unknown(base.reason)]*10;road_reason=closure_reason='guard_unavailable'
        reason=base.reason;variation=None
        long_ok=isinstance(longitudinal,LongitudinalGuardEvidence) and longitudinal.valid_at(binding,raw.t)
        speed_ok=(self.startup_noise.binding==binding and self.startup_noise.information_t<=raw.ego.v.source_t<=raw.t<=self.startup_noise.valid_until_t
            and self.startup_noise.speed_sigma_mps>0 and self.startup_noise.correlation_bound==0.)
        long_ok=long_ok and speed_ok
        if long_ok:self._calibrate_ax(sample,level_evidence,longitudinal)
        eligible=(long_ok and self.ax_certificate is not None and raw.t<=self.ax_certificate.valid_until_t
            and base.state is not None and base.covariance is not None
            and (base.valid or base.reason=='joint_uncertainty_unqualified')
            and base.model_reason=='forecast_model_supported' and base.motion_reason=='model_supported_motion')
        if not long_ok:
            self.clear_guard();reason='longitudinal_guard_evidence_unavailable' if speed_ok else 'speed_guard_noise_evidence_unavailable'
        elif self.ax_certificate is None or raw.t>self.ax_certificate.valid_until_t:
            self.clear_guard();reason='ax_guard_calibration_unavailable'
        elif not eligible:self.clear_guard()
        else:
            quiet,road_reason,variation=self.road.update(raw.t,base.information_t,base.state[3])
            closure_ok,closure_reason=self._closure(sample,base,longitudinal,imu_noise)
            reason=road_reason if not quiet else closure_reason if not closure_ok else 'force_state_guard_tracking'
            until=min(base.valid_until_t,longitudinal.valid_until_t,self.ax_certificate.valid_until_t,parameters.valid_until_t,self.startup_noise.valid_until_t,
                base.information_t+self.settings.ekf.information_max_age_s,
                self.closure[2][1]+self.config.weak_stride_cycles*.01 if self.closure else raw.t)
            evidence=base.provenance+(longitudinal.provenance,self.ax_certificate.provenance,
                'causal-gravity-variation-guard;weak-longitudinal-closure;not-independent-fusion')
            if self.closure is not None:evidence+=(f'weak-source-window:{self.closure[2][0]:.9f}:{self.closure[2][1]:.9f}',)
            def ch(value,source,info,variance=None):
                return EstimateChannel(float(value),True,'conditional_guard_supported',source,info,until,variance,evidence)
            channels[5]=ch(base.ay_bias.value,base.ay_bias.source_t,base.calibration_information_t)
            channels[6]=ch(base.gyro_bias.value,base.gyro_bias.source_t,base.calibration_information_t)
            channels[7]=ch(self.ax_certificate.bias,self.ax_certificate.support_end_t,self.ax_certificate.information_t,self.ax_certificate.variance)
            if quiet and closure_ok:
                x,P=base.state,base.covariance;info=base.information_t;v=raw.ego.v.value
                if P[0][0]<=self.settings.ekf.variance_caps[0] and P[1][1]<=self.settings.ekf.variance_caps[1]:
                    channels[0]=ch(x[0],raw.t,info,P[0][0]);channels[1]=ch(atan2(x[0],v),raw.t,info,P[0][0]*(v/(v*v+x[0]**2))**2)
                    channels[2]=ch(x[1],raw.ego.r.source_t,min(info,raw.ego.r.source_t),P[1][1])
                    if base.valid:
                        channels[3]=ch(base.bank_rad,raw.t,info,P[3][3]/(9.81**2-x[3]**2))
                        channels[4]=ch(x[3],raw.t,info,P[3][3])
                        if base.corrected_ay_variance<=self.config.max_correction_std**2:
                            channels[8]=ch(base.corrected_ay.signal.value,raw.ay.source_t,base.corrected_ay.correction.information_t,base.corrected_ay_variance)
                        cross=base.raw_ay_noise_cross_state[4]
                        specific_variance=imu_noise.ay_variance+P[4][4]-2*cross
                        if 0<=specific_variance<=self.config.max_correction_std**2:
                            channels[9]=ch(raw.ay.value-x[4],raw.ay.source_t,base.calibration_information_t,specific_variance)
            for k in (0,1,2,3,4,8,9):
                if not channels[k].valid:channels[k]=unknown(reason if reason!='force_state_guard_tracking' else 'conditional_uncertainty_unqualified')
        estimate=BackendEstimate(raw.frame_id,sample.m3_epoch,raw.t,clock_id,'force_state_guard',reason,*channels,
            parameters.version,base.state,base.covariance,('vy','r','br','gravity','bay','rear_scale'),
            'conditional_on_rear_model_flat_grade_and_calibration;temporal_witness_not_parameter_identification',regression_vy=channels[0])
        closure=self.closure
        return GuardFrame(estimate,base,reason,road_reason,closure_reason,closure[0] if closure else None,
            closure[1] if closure else None,closure[2] if closure else None,variation,self.road.detected_t,self.ax_certificate)
