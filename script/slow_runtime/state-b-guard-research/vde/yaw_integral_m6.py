"""Isolated yaw input-output parameter learning; no M3 state in the regression.

Eliminate vy analytically from the constant-speed linear bicycle model. Apply
derivatives to fixed modulating functions, not noisy measurements. Original M5
controls UPDATE permission; archived raw history has its own sensor evidence.
Overlapping windows REPLACE information, never multiply it as independent data.
"""
from collections import deque
from dataclasses import dataclass
from math import isfinite

import numpy as np
from scipy.optimize import least_squares

from .ay_bias_pilot import nominal_signature
from .bias_feedback import FrameId
from .lateral_calibration import SensorBinding, provenance_ok


@dataclass(frozen=True)
class YawIntegralConfig:
    window_s: float = 2.
    sample_period_s: float = .01
    attempt_period_s: float = .2
    source_max_age_s: float = .03
    min_speed_mps: float = 8.
    max_speed_span_mps: float = .5
    max_road_steer_rad: float = .08
    max_wheel_yaw_radps: float = .5
    min_relative_singular: float = 2.5
    min_singular_ratio: float = .01
    max_normalized_residual: float = 25.
    lower_ratio: float = 10.
    upper_ratio: float = 100.
    reweight_passes: int = 2
    max_evaluations: int = 80

    def __post_init__(self):
        if any(not isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('finite positive integral configuration required')
        n = round(self.window_s/self.sample_period_s)
        if n < 10 or n % 2 or abs(n*self.sample_period_s-self.window_s)>1e-9:
            raise ValueError('even original-source intervals required for Simpson quadrature')
        if self.lower_ratio >= self.upper_ratio or self.min_singular_ratio > 1:
            raise ValueError('invalid parameter or information bounds')


@dataclass(frozen=True)
class YawM5Evidence:
    frame_id: FrameId
    m3_epoch: int
    t: float
    clock_id: str
    gate_open: bool
    state_qualified: bool
    correction_qualified: bool
    prediction: bool
    degraded: bool
    observation_added: bool
    valid_until_t: float | None
    reason: str
    original_packet_sha256: str
    original_covariance_reference: str

    def __post_init__(self):
        if any(type(getattr(self,k)) is not bool for k in ('gate_open','state_qualified','correction_qualified',
                'prediction','degraded','observation_added')):
            raise ValueError('explicit original M5 booleans required')


@dataclass(frozen=True)
class YawRawInput:
    frame_id: FrameId
    m3_epoch: int
    t: float
    clock_id: str
    coordinate_contract: str
    speed: object
    steering_wheel: object
    yaw_rate: object
    wheels: tuple
    sensors: object
    steering_sigma_rad: float
    rho_relative_sigma: float
    speed_wheel_noise_independent: bool
    parameters: object
    m5: YawM5Evidence


@dataclass(frozen=True)
class YawLearningPermit:
    binding: SensorBinding
    m3_epoch: int
    nominal_signature: tuple
    information_t: float
    valid_until_t: float
    provenance: str
    imu_rate_hz: int = 100
    scope: str = 'isolated_yaw_integral_M6_no_feedback_no_UI'

    def valid_at(self, item, nominal):
        return (self.scope == 'isolated_yaw_integral_M6_no_feedback_no_UI' and self.imu_rate_hz == 100
            and self.binding == SensorBinding(item.frame_id.session_id,item.frame_id.sensor_epoch,
                item.coordinate_contract,item.clock_id) and self.m3_epoch == item.m3_epoch
            and self.nominal_signature == nominal_signature(nominal) and provenance_ok(self.provenance)
            and self.information_t <= item.t <= self.valid_until_t)


def bicycle_coefficients(theta, speed, nominal):
    cf, cr = theta
    lf, lr = nominal.lf_m, nominal.lr_m
    rho, length = nominal.inertia_kgm2/nominal.mass_kg, lf+lr
    a1 = (cf+cr+(lf*lf*cf+lr*lr*cr)/rho)/speed
    a0 = cf*cr*length**2/(rho*speed**2)+(lr*cr-lf*cf)/rho
    b1, b0 = lf*cf/rho, cf*cr*length/(rho*speed)
    return np.array([a1,a0,b1,b0])


def modulating_weights(count, period):
    """Four functions w=w'=0 at boundaries, zero mean/first moment.

    Discrete moment projections remove quadrature leakage of low-degree nuisance
    terms. Only known weights are differentiated. All raw sample row correlations
    are retained by subsequent covariance multiplication.
    """
    if count < 11 or count % 2 != 1: raise ValueError('odd Simpson sample count required')
    t = np.arange(count)*period
    duration, u = t[-1], t/t[-1]
    q = np.ones(count);q[1:-1:2]=4.;q[2:-1:2]=2.;q*=period/3.
    specs = (((1,1.,'cos'),(2,-1.,'cos')),
             ((1,5./16,'sin'),(2,-1.,'sin'),(3,9./16,'sin')),
             ((2,1.,'cos'),(3,-1.,'cos')),
             ((2,7./18,'sin'),(3,-1.,'sin'),(4,10./18,'sin')))
    arrays = []
    x = 2*u-1
    for spec in specs:
        w=np.zeros(count);dw=w.copy();ddw=w.copy()
        for harmonic,amplitude,kind in spec:
            freq=2*np.pi*harmonic/duration; angle=2*np.pi*harmonic*u
            if kind=='cos':
                w+=amplitude*np.cos(angle);dw-=amplitude*freq*np.sin(angle);ddw-=amplitude*freq**2*np.cos(angle)
            else:
                w+=amplitude*np.sin(angle);dw+=amplitude*freq*np.cos(angle);ddw-=amplitude*freq**2*np.sin(angle)
        a,b,c=q*w,-q*dw,q*ddw
        def remove_moments(v, degree):
            poly=np.vstack([x**k for k in range(degree+1)])
            return v-poly.T@np.linalg.solve(poly@poly.T,poly@v)
        a=remove_moments(a,1);b=remove_moments(b,2);c=remove_moments(c,3)
        scale=np.sqrt(np.sum(q*w*w))
        arrays.append((a/scale,b/scale,c/scale))
    return tuple(np.array([row[k] for row in arrays]) for k in range(3))


@dataclass(frozen=True)
class YawWindow:
    source_times: tuple
    yaw: tuple
    steer: tuple
    speed: tuple
    speed_source_times: tuple
    packet_digests: tuple
    covariance_references: tuple
    input_evidence: object
    mean_speed: float
    start_t: float
    end_t: float


def integral_residual(theta, window, nominal, weights):
    a,b,c=weights
    yaw,steer=np.asarray(window.yaw),np.asarray(window.steer)
    a1,a0,b1,b0=bicycle_coefficients(theta,window.mean_speed,nominal)
    return (c+a1*b+a0*a)@yaw-(b1*b+b0*a)@steer


def integral_jacobian(theta, window, nominal, weights):
    a,b,_=weights;v=window.mean_speed
    r0,r1=a@window.yaw,b@window.yaw
    d0,d1=a@window.steer,b@window.steer
    cf,cr=theta;lf,lr=nominal.lf_m,nominal.lr_m
    rho,length=nominal.inertia_kgm2/nominal.mass_kg,lf+lr
    columns=[]
    for da1,da0,db1,db0 in (
        ((1+lf*lf/rho)/v, cr*length**2/(rho*v*v)-lf/rho,lf/rho,cr*length/(rho*v)),
        ((1+lr*lr/rho)/v, cf*length**2/(rho*v*v)+lr/rho,0.,cf*length/(rho*v))):
        columns.append(da1*r1+da0*r0-db1*d1-db0*d0)
    return np.array(columns).T


def integral_covariance(theta, window, nominal, weights):
    a,b,c=weights;v=window.mean_speed
    item=window.input_evidence;e=item.sensors
    cf,cr=theta;lf,lr=nominal.lf_m,nominal.lr_m
    rho,length=nominal.inertia_kgm2/nominal.mass_kg,lf+lr
    a1,a0,b1,b0=bicycle_coefficients(theta,v,nominal)
    yr=c+a1*b+a0*a;ds=-(b1*b+b0*a)
    raw=e.gyro_sigma_radps**2*(yr@yr.T)
    raw+=(item.steering_sigma_rad/nominal.steering_ratio)**2*(ds@ds.T)
    r0,r1=a@window.yaw,b@window.yaw
    d0,d1=a@window.steer,b@window.steer
    gv=-a1/v*r1-2*cf*cr*length**2/(rho*v**3)*r0+b0/v*d0
    # A held speed-noise draw is one source, not two independent 100Hz samples.
    source_weights={}
    for stamp in window.speed_source_times:source_weights[stamp]=source_weights.get(stamp,0.)+1/len(window.speed)
    speed=np.outer(gv,gv)*e.speed_sigma_mps**2*sum(w*w for w in source_weights.values())
    gr=-(lf*lf*cf+lr*lr*cr)/(rho*rho*v)*r1-a0/rho*r0+b1/rho*d1+b0/rho*d0
    inertia=np.outer(gr,gr)*(rho*item.rho_relative_sigma)**2
    # Three-block bound allows unknown cross correlation between the raw block,
    # speed and common inertia. Within the raw block the reviewed
    # M10 independent-source acquisition law is the explicit assumption.
    covariance=3*(raw+speed+inertia)
    return (covariance+covariance.T)/2,tuple(tuple(map(tuple,x)) for x in (raw,speed,inertia))


@dataclass(frozen=True)
class YawIntegralResult:
    updated: bool
    reason: str
    update_count: int
    theta: tuple
    covariance: tuple
    quality: str
    attempted: bool = False
    window: YawWindow | None = None
    residual: tuple | None = None
    residual_covariance: tuple | None = None
    relative_singular: tuple | None = None
    normalized_residual: float | None = None
    last_estimate_t: float | None = None
    UI_M6_locked: bool = True
    applied_to_M3: bool = False
    uncertainty_scope: str = 'conditional_window_linear_model_raw_noise_rho_track;not_calibrated_confidence'


class YawIntegralM6:
    def __init__(self, nominal, permit, config=YawIntegralConfig()):
        if (not isinstance(permit,YawLearningPermit) or permit.imu_rate_hz!=100
                or permit.scope!='isolated_yaw_integral_M6_no_feedback_no_UI'
                or permit.nominal_signature!=nominal_signature(nominal) or not provenance_ok(permit.provenance)
                or not isfinite(permit.information_t) or not isfinite(permit.valid_until_t)
                or not permit.information_t<=permit.valid_until_t):
            raise ValueError('explicit isolated yaw-only 100Hz permit required')
        self.nominal,self.permit,self.config=nominal,permit,config
        self._nominal=np.array([nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg])
        self._theta=self._nominal.copy();self._p=np.diag([400.,400.])
        self._count=0;self._estimate_t=self._attempt_t=self._last=self._source=None
        self._seen={};self._history=deque(maxlen=round(config.window_s/config.sample_period_s)+1)
        self._weights=modulating_weights(self._history.maxlen,config.sample_period_s)

    def result(self, reason='held', **details):
        return YawIntegralResult(False,reason,self._count,tuple(map(float,self._theta)),
            tuple(map(tuple,self._p)), 'identified_held' if self._count else 'nominal_initial',
            last_estimate_t=self._estimate_t,**details)

    def _clear(self):
        self._history.clear();self._source=None;self._seen.clear()

    def _sensor_reason(self,item):
        c=self.config;t=item.t;e=item.sensors;g=item.m5;p=item.parameters
        if (not self.permit.valid_at(item,self.nominal) or g.frame_id!=item.frame_id or g.m3_epoch!=item.m3_epoch
                or g.t!=t or g.clock_id!=item.clock_id or not g.original_covariance_reference
                or len(g.original_packet_sha256)!=64):return 'identity_clock_epoch_or_evidence_mismatch'
        if (not e.valid_at(self.permit.binding,t) or not e.wheel_applicability
                or e.wheel_law!='body_longitudinal_v_plus_minus_track_yaw'
                or item.speed_wheel_noise_independent is not True
                or not isfinite(item.steering_sigma_rad) or item.steering_sigma_rad<=0
                or not 0<item.rho_relative_sigma<=.1):return 'raw_acquisition_evidence_invalid'
        if (p is None or p.owner!='M6.nominal_only' or p.version!=0 or p.m3_epoch!=item.m3_epoch
                or p.clock_id!=item.clock_id or p.frame_id.session_id!=item.frame_id.session_id
                or p.frame_id.sensor_epoch!=item.frame_id.sensor_epoch or p.effective_cycle>item.frame_id.cycle_id
                or tuple(p.ratios)!=tuple(self._nominal) or p.rho_m2!=self.nominal.inertia_kgm2/self.nominal.mass_kg
                or not p.information_t<=t<=p.valid_until_t):return 'upstream_nominal_authority_changed'
        signals={'speed':item.speed,'steer':item.steering_wheel,'gyro':item.yaw_rate}
        if len(item.wheels)!=4:return 'four_wheel_sources_required'
        signals.update({'wheel_'+str(i):s for i,s in enumerate(item.wheels)})
        for name,s in signals.items():
            if (s is None or s.valid is not True or s.value is None or s.source_t is None
                    or not isfinite(s.value) or not isfinite(s.source_t)
                    or s.source_t<e.information_t
                    or not 0<=t-s.source_t<=c.source_max_age_s+1e-9):return name+':missing_future_or_stale'
            old=self._seen.get(name)
            if old and (s.source_t<old[0] or s.source_t==old[0] and s.value!=old[1]):return name+':relabel_or_reversal'
            self._seen[name]=(s.source_t,s.value)
        w=[s.value for s in item.wheels]
        yaw=((w[1]-w[0])+(w[3]-w[2]))/(2*e.track_m)
        if (item.speed.value<c.min_speed_mps or abs(sum(w)/4-item.speed.value)>.15
                or abs((w[1]-w[0]-w[3]+w[2])/e.track_m)>.12
                or abs(yaw)>c.max_wheel_yaw_radps
                or abs(item.yaw_rate.value)>c.max_wheel_yaw_radps
                or abs(item.steering_wheel.value/self.nominal.steering_ratio)>c.max_road_steer_rad):return 'raw_sensor_model_domain'
        return None

    def step(self,item):
        c=self.config;t=item.t;fid=item.frame_id
        stamp=(fid.session_id,fid.sensor_epoch,item.m3_epoch,item.clock_id,fid.cycle_id,t)
        discontinuity=self._last is not None and (stamp[:4]!=self._last[:4]
            or stamp[4]!=self._last[4]+1 or abs(t-self._last[5]-.01)>1e-9)
        self._last=stamp
        if discontinuity:
            self._clear();return self.result('frame_or_clock_discontinuity')
        why=self._sensor_reason(item)
        if why:
            self._clear();return self.result(why)
        fresh=item.yaw_rate.source_t==t
        if fresh:
            if item.steering_wheel.source_t!=t:
                self._clear();return self.result('new_gyro_steer_not_coincident')
            if self._source is not None and abs(t-self._source-c.sample_period_s)>1e-9:
                self._history.clear()
            yaw=item.yaw_rate.value
            self._history.append((t,yaw,item.steering_wheel.value/self.nominal.steering_ratio,
                                  item.speed.value,item.m5.original_packet_sha256,item.m5.original_covariance_reference,
                                  item.speed.source_t))
            self._source=t
        g=item.m5
        if not g.gate_open:return self.result('m5_closed:'+g.reason)
        if (not g.state_qualified or not g.correction_qualified or g.prediction or g.degraded
                or g.valid_until_t is None or t>g.valid_until_t):return self.result('m5_permission_unqualified_or_expired')
        if not fresh or not g.observation_added:return self.result('held_or_no_new_physical_source')
        if len(self._history)<self._history.maxlen:return self.result('raw_window_warmup')
        if self._attempt_t is not None and t-self._attempt_t<c.attempt_period_s-1e-9:return self.result('fit_cadence_hold')
        self._attempt_t=t
        history=list(self._history)
        speeds=np.array([s[3] for s in history])
        if np.ptp(speeds)>c.max_speed_span_mps:return self.result('window_speed_not_quasi_constant',attempted=True)
        window=YawWindow(tuple(s[0] for s in history),tuple(s[1] for s in history),tuple(s[2] for s in history),
            tuple(speeds),tuple(s[6] for s in history),tuple(s[4] for s in history),tuple(s[5] for s in history),item,
            float(np.mean(speeds)),history[0][0],history[-1][0])
        if abs(window.end_t-window.start_t-c.window_s)>1e-9:return self.result('incomplete_original_time_window',attempted=True)
        theta=self._theta.copy()
        try:
            with np.errstate(over='raise',invalid='raise',divide='raise'):
                for _ in range(c.reweight_passes):
                    covariance,_=integral_covariance(theta,window,self.nominal,self._weights)
                    chol=np.linalg.cholesky(covariance)
                    solution=least_squares(lambda q:np.linalg.solve(chol,integral_residual(q,window,self.nominal,self._weights)),theta,
                        jac=lambda q:np.linalg.solve(chol,integral_jacobian(q,window,self.nominal,self._weights)),
                        bounds=(c.lower_ratio,c.upper_ratio),x_scale=self._nominal,max_nfev=c.max_evaluations,
                        ftol=1e-9,xtol=1e-9,gtol=1e-9)
                    if not solution.success:raise ValueError('optimizer did not converge')
                    theta=solution.x
                covariance,_=integral_covariance(theta,window,self.nominal,self._weights)
                chol=np.linalg.cholesky(covariance)
                residual=integral_residual(theta,window,self.nominal,self._weights)
                jac=np.linalg.solve(chol,integral_jacobian(theta,window,self.nominal,self._weights))
                singular=np.linalg.svd(jac*self._nominal,compute_uv=False)
                score=float(np.linalg.norm(np.linalg.solve(chol,residual))**2/2)
                details=dict(attempted=True,window=window,residual=tuple(residual),residual_covariance=tuple(map(tuple,covariance)),
                             relative_singular=tuple(singular),normalized_residual=score)
                if min(theta-c.lower_ratio)<1e-5 or min(c.upper_ratio-theta)<1e-5:return self.result('candidate_active_parameter_bound',**details)
                if singular[-1]<c.min_relative_singular or singular[-1]/singular[0]<c.min_singular_ratio:
                    return self.result('insufficient_two_ratio_information',**details)
                if score>c.max_normalized_residual:return self.result('yaw_input_output_model_inconsistent',**details)
                p=np.linalg.inv(jac.T@jac);p=(p+p.T)/2
                if not np.isfinite(theta).all() or np.linalg.eigvalsh(p).min()<=0:raise ValueError('invalid fitted point/covariance')
        except (ValueError,FloatingPointError,np.linalg.LinAlgError):
            return self.result('integral_fit_numeric_failure',attempted=True,window=window)
        self._theta,self._p=theta,p;self._count+=1;self._estimate_t=t
        return YawIntegralResult(True,'yaw_integral_parameters_updated',self._count,tuple(theta),tuple(map(tuple,p)),
            'identified_conditional',last_estimate_t=t,**details)
