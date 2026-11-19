"""M3 research: front-force elimination, causal IMU inputs and model guard.

For front/rear lateral forces at lf/-lr, Fy=m*a_specific and
Mz=lf*m*a_specific-(lf+lr)*Fyr. Thus neither Cf nor longitudinal front
drive force needs to be guessed. Rear force/inertia applicability remains
conditional evidence, not an identified or universally stable parameter.

Raw ay is a PROCESS INPUT, never also a measurement. A held ay noise term
is propagated with its state cross covariance; cross-channel gyro/ay noise
is retained. Schmidt nuisances [br,bay,rear_scale] retain their priors and
cross terms. No simulator, file, GT, M6 or scoring dependency.
"""
from collections import deque
from dataclasses import dataclass
from math import asin, atan2, radians, sin

import numpy as np

from .bank_aware_m3 import (BankAwareM3Runtime, BankM3Config, BankM3Result,
                           LaunchGuard, calibration_frame)
from .bias_removal import Signal, _finite_number, _signal_reason
from .excitation_adapter import DeclaredLateralCorrection
from .excitation_gate import Correction
from .lateral_calibration import SensorBinding, provenance_ok


@dataclass(frozen=True)
class RearForceEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    nominal_signature: tuple  # m, Iz, lf, lr, Cr; not a reference input
    rear_scale_sigma: float
    model_law: str
    approved: bool
    provenance: str

    def valid_at(self, binding, t, nominal):
        expected = (nominal.mass_kg, nominal.inertia_kgm2, nominal.lf_m,
                    nominal.lr_m, nominal.cr_n_per_rad)
        return (self.binding == binding and self.approved is True and self.nominal_signature == expected
            and all(_finite_number(v) for v in (self.information_t,self.valid_until_t,self.rear_scale_sigma))
            and self.information_t <= t <= self.valid_until_t and 0 < self.rear_scale_sigma <= .05
            and self.model_law == 'rear-linear-force_front-resultant-at-lf'
            and provenance_ok(self.provenance))


@dataclass(frozen=True)
class ForceBalanceConfig:
    gyro_bias_prior_sigma: float = radians(.05)
    ay_bias_prior_sigma: float = .05
    gravity_process_density: float = .04
    max_gravity_std_mps2: float = .15
    max_gravity_rad: float = radians(15.)
    guard_nis_mean_limit: float = 9.
    guard_policy: str = 'innovation'

    def __post_init__(self):
        if self.guard_policy not in ('innovation','acceleration'):
            raise ValueError('explicit research motion guard policy required')
        for name,v in vars(self).items():
            if name != 'guard_policy' and (not _finite_number(v) or v <= 0):
                raise ValueError('positive finite research configuration required')


def force_dynamics(x, speed, ay_raw, nominal):
    """State [vy,r,br,g,bay,rear_scale], raw ay is held in SI."""
    p = nominal
    rear = x[0]-p.lr_m*x[1]
    alpha = -atan2(rear,speed)
    fy = p.cr_n_per_rad*x[5]*alpha
    df = -p.cr_n_per_rad*x[5]*speed/(speed*speed+rear*rear)
    scale = p.lf_m*p.mass_kg/p.inertia_kgm2
    lever = (p.lf_m+p.lr_m)/p.inertia_kgm2
    specific = ay_raw-x[4]
    f = np.array([specific-speed*x[1]-x[3],scale*specific-lever*fy,0.,0.,0.,0.])
    a = np.zeros((6,6))
    a[0,1] = -speed; a[0,3] = -1.; a[0,4] = -1.
    a[1,0] = -lever*df; a[1,1] = lever*p.lr_m*df
    a[1,4] = -scale; a[1,5] = -lever*p.cr_n_per_rad*alpha
    b = np.array([1.,scale,0.,0.,0.,0.])
    return f,a,b


def force_step(x, speed, ay_raw, dt, nominal):
    """RK4 state, state Jacobian, held raw-ay noise sensitivity."""
    eye = np.eye(6)
    k1,a1,b1 = force_dynamics(x,speed,ay_raw,nominal)
    k2,a2,b2 = force_dynamics(x+dt/2*k1,speed,ay_raw,nominal)
    d2 = a2 @ (eye+dt/2*a1); g2 = a2 @ (dt/2*b1)+b2
    k3,a3,b3 = force_dynamics(x+dt/2*k2,speed,ay_raw,nominal)
    d3 = a3 @ (eye+dt/2*d2); g3 = a3 @ (dt/2*g2)+b3
    k4,a4,b4 = force_dynamics(x+dt*k3,speed,ay_raw,nominal)
    d4 = a4 @ (eye+dt*d3); g4 = a4 @ (dt*g3)+b4
    return (x+dt/6*(k1+2*k2+2*k3+k4),eye+dt/6*(a1+2*d2+2*d3+d4),
            dt/6*(b1+2*g2+2*g3+g4))


def correlated_input_prediction(p, cross, phi, gain, variance, process):
    """The SAME held input noise may already be correlated with state error."""
    mapped = phi @ cross
    pp = (phi @ p @ phi.T+np.outer(gain,gain)*variance
          +np.outer(mapped,gain)+np.outer(gain,mapped)+process)
    return (pp+pp.T)/2,mapped+gain*variance


def nuisance_gyro_update(x,p,innovation,variance):
    h = np.array([0.,1.,1.,0.,0.,0.])
    s = float(h @ p @ h+variance)
    k = p @ h/s; k[[2,4,5]] = 0.
    j = np.eye(6)-np.outer(k,h)
    pp = j @ p @ j.T+np.outer(k,k)*variance
    return x+k*innovation,(pp+pp.T)/2,k,j,s


class ModelConsistencyGuard:
    """Forecast innovation persistence; no iid chi-square confidence claim."""
    def __init__(self,ekf,limit):
        self.ekf,self.limit = ekf,limit
        self.window = deque(maxlen=ekf.min_yaw_updates)

    def clear(self):
        self.window.clear()

    def add(self,r_source,force_source,nis):
        if not self.window or (r_source > self.window[-1][0] and force_source > self.window[-1][1]):
            self.window.append((r_source,force_source,nis))

    def status(self,now):
        if len(self.window) < self.ekf.min_yaw_updates:
            return False,'model_evidence_count',None
        start,end = self.window[0],self.window[-1]
        if min(end[:2])-min(start[:2]) < self.ekf.min_information_span_s-1e-9:
            return False,'model_evidence_span',None
        score = sum(v[2] for v in self.window)/len(self.window)
        if now-min(end[:2]) > self.ekf.information_max_age_s+1e-9:
            return False,'model_evidence_stale',score
        if score > self.limit:
            return False,'forecast_model_inconsistent',score
        return True,'forecast_model_supported',score


@dataclass(frozen=True)
class ForceBalanceResult(BankM3Result):
    model_reason: str = 'model_unchecked'
    model_information_t: float | None = None
    model_guard_score: float | None = None
    force_input_source_t: float | None = None
    force_input_new_information: bool = False
    raw_ay_noise_cross_state: tuple | None = None
    nominal_force_residual: float | None = None
    nominal_force_variance: float | None = None
    nominal_force_status: str = 'unknown'


class ForceBalanceM3Runtime(BankAwareM3Runtime):
    """New opt-in variant; original bank runtime and UI remain untouched."""
    def __init__(self,settings,startup_noise,config=ForceBalanceConfig()):
        super().__init__(settings,startup_noise,config)

    def _clear_filter(self):
        self._x = self._p = self._token = self._model_token = self._noise_token = None
        self._sources = {}
        self._previous_force = self._previous_speed = self._previous_variance = None
        self._ay_noise_t = None; self._ay_noise_cross = np.zeros(6)
        self._last_r = self._force_information_t = self._information_t = None
        self._guard = ModelConsistencyGuard(self.settings.ekf,self.config.guard_nis_mean_limit)
        self._acceleration_guard = LaunchGuard(BankM3Config(),self.startup_noise,self.settings.ekf.min_speed_mps)

    def step(self,sample,*,clock_id,level_evidence=None,imu_noise=None,projection=None,rear_model=None):
        raw,cfg,ekf,p = sample.raw,self.config,self.settings.ekf,self.settings.nominal
        binding = SensorBinding.from_sample(sample,clock_id)
        context = None; model = None
        contract_reason = 'contract_unchecked'; motion_reason = 'motion_unchecked'; model_reason = 'model_unchecked'
        used = (); nis = score = force_source = None; new_force = False
        nominal_residual = nominal_variance = None; nominal_status = 'unknown'

        def result(valid,reason,correction=None,variance=None,cc=None):
            c = context.certificate if context else None
            y = context.yaw_certificate if context else None
            prov = (c.provenance,y.provenance,context.noise.provenance,context.projection.provenance) if context else ()
            if model: prov += (model.provenance,)
            until = min(context.valid_until_t,model.valid_until_t) if context and model else None
            return ForceBalanceResult(frame_id=raw.frame_id,m3_epoch=sample.m3_epoch,t=raw.t,clock_id=clock_id,
                valid=valid,reason=reason,contract_reason=contract_reason,motion_reason=motion_reason,
                vy_mps=float(self._x[0]) if valid else None,beta_rad=atan2(self._x[0],raw.ego.v.value) if valid else None,
                yaw_rate_radps=float(self._x[1]) if valid else None,
                bank_rad=asin(self._x[3]/9.81) if valid else None,gravity_mps2=float(self._x[3]) if valid else None,
                ay_bias=c.bias if c else None,gyro_bias=y.bias if y else None,
                corrected_ay=correction,corrected_ay_variance=variance,correction_joint_covariance=cc,
                state=tuple(map(float,self._x)) if self._x is not None else None,
                covariance=tuple(tuple(map(float,row)) for row in self._p) if self._p is not None else None,
                imu_updates=used,information_t=self._information_t,gravity_information_t=self._information_t,
                valid_until_t=until,calibration_id=c.calibration_id if c else None,
                calibration_information_t=c.information_t if c else None,
                calibration_support_end_t=c.support_end_t if c else None,provenance=prov,nis=nis,
                model_reason=model_reason,model_information_t=model.information_t if model else None,
                model_guard_score=score,force_input_source_t=force_source,force_input_new_information=new_force,
                raw_ay_noise_cross_state=tuple(map(float,self._ay_noise_cross)) if self._x is not None else None,
                nominal_force_residual=nominal_residual,nominal_force_variance=nominal_variance,
                nominal_force_status=nominal_status)

        if binding != self._binding:
            if (raw.frame_id.cycle_id != 0 or self._binding is not None
                and binding.session_id == self._binding.session_id and binding.sensor_epoch <= self._binding.sensor_epoch):
                self._protocol_failed = True
            else:
                self._protocol_failed = False; self._stamp = None; self._clear_filter()
            self._binding = binding
        if (self._protocol_failed or not _finite_number(raw.t) or raw.ego.t != raw.t
            or type(sample.m3_epoch) is not int or sample.m3_epoch < 0
            or self._stamp is not None and (raw.frame_id.cycle_id != self._stamp[0]+1
                or abs(raw.t-self._stamp[1]-.01) > ekf.timestamp_tolerance_s)):
            self._protocol_failed = True; self._clear_filter()
            return result(False,'protocol_reset_required')
        self._stamp = (raw.frame_id.cycle_id,raw.t)
        if self._m3_epoch is not None and sample.m3_epoch != self._m3_epoch:
            if sample.m3_epoch <= self._m3_epoch:
                self._protocol_failed = True; self._clear_filter()
                return result(False,'m3_epoch_must_advance')
            self._clear_filter()
        self._m3_epoch = sample.m3_epoch
        assumptions = self.settings.assumptions
        if (raw.coordinate_contract != ekf.coordinate_contract or not all(getattr(assumptions,n) is True for n in
            ('calibrated_steering','body_aligned_gyro','longitudinal_speed_at_cog','nominal_parameters_applicable'))):
            self._clear_filter(); return result(False,'nonplanar_model_assumptions_unconfirmed')
        road = self.calibration.update(sample,clock_id=clock_id,level_evidence=level_evidence)
        context,contract_reason = calibration_frame(sample,clock_id,road,imu_noise,projection)
        if context is None:
            self._clear_filter(); return result(False,contract_reason)
        if not isinstance(rear_model,RearForceEvidence) or not rear_model.valid_at(binding,raw.t,p):
            self._clear_filter(); return result(False,'rear_force_model_evidence_unavailable_or_incompatible')
        model = rear_model
        if any(isinstance(s,Signal) and _finite_number(s.source_t) and model.information_t > s.source_t
               for s in (raw.ay,raw.ego.r,raw.ego.v)):
            self._clear_filter(); return result(False,'rear_model_not_effective_at_input_time')
        tokens = (context.certificate,context.yaw_certificate),model,context.noise
        if self._token is not None and (self._token,self._model_token,self._noise_token) != tokens:
            self._clear_filter(); return result(False,'evidence_change_requires_new_acquisition')
        self._token,self._model_token,self._noise_token = tokens
        controls = {'v':raw.ego.v,'steer':sample.steering_wheel_angle,'r':raw.ego.r,'ay':raw.ay,
                    'standstill':raw.ego.standstill}
        for name,s in controls.items():
            why = _signal_reason(name,s,raw.t,ekf.control_max_age_s,self._sources.get(name))
            if why is not None:
                self._clear_filter(); return result(False,name+':'+why.value)
        for name in ('r','ay'):
            last = self._sources.get(name)
            if (last is None or controls[name].source_t > last[0]) and abs(raw.t-controls[name].source_t) > ekf.timestamp_tolerance_s:
                self._clear_filter(); return result(False,'new_delayed_'+name+'_unsupported')
        for name,s in controls.items(): self._sources[name] = (s.source_t,s.value)
        speed = raw.ego.v.value; delta = sample.steering_wheel_angle.value/p.steering_ratio
        if type(raw.ego.standstill.value) is not bool or raw.ego.standstill.value is not False or speed < ekf.min_speed_mps:
            self._clear_filter(); return result(False,'stopped_low_speed_or_unavailable')
        if speed > ekf.max_speed_mps or abs(delta) > ekf.max_road_steer_rad:
            self._clear_filter(); return result(False,'control_outside_envelope')
        motion_reason = 'model_evidence_pending'
        if cfg.guard_policy == 'acceleration':
            ready,motion_reason = self._acceleration_guard.update(sample)
            if not ready:
                self._x = self._p = self._previous_force = self._previous_speed = None
                self._ay_noise_cross = np.zeros(6); self._ay_noise_t = None
                self._guard.clear(); self._information_t = None
                return result(False,motion_reason)
        c,y,n = context.certificate,context.yaw_certificate,context.noise
        if self._x is None:
            self._x = np.array([0.,0.,y.bias.value,0.,c.bias.value,1.])
            self._p = np.zeros((6,6)); self._p[:2,:2] = np.asarray(ekf.initial_covariance)[:2,:2]
            # 3*diag dominates every unknown 3-nuisance correlation with these marginals.
            self._p[2,2] = 3*cfg.gyro_bias_prior_sigma**2
            self._p[4,4] = 3*cfg.ay_bias_prior_sigma**2
            self._p[5,5] = 3*model.rear_scale_sigma**2
            self._p[3,3] = (9.81*sin(cfg.max_gravity_rad)/3)**2
            self._last_r = y.bias.source_t
        try:
            with np.errstate(over='raise',invalid='raise',divide='raise'):
                predicted_cross = np.zeros(6)
                if self._previous_force is not None:
                    ay = self._previous_force
                    if raw.t-ay.source_t > ekf.control_max_age_s+1e-9 or ay.source_t <= c.support_end_t:
                        self._clear_filter(); return result(False,'force_input_stale_or_calibration_reused')
                    self._x,phi,gain = force_step(self._x,self._previous_speed,ay.value,.01,p)
                    q = np.diag([*ekf.process_spectral_density[:2],0.,cfg.gravity_process_density,0.,0.])*.01
                    self._p,predicted_cross = correlated_input_prediction(self._p,self._ay_noise_cross,
                        phi,gain,self._previous_variance,q)
                    force_source = ay.source_t
                    new_force = self._force_information_t is None or force_source > self._force_information_t
                    self._force_information_t = force_source
                current_cross = predicted_cross if force_source == raw.ay.source_t else np.zeros(6)
                fresh = raw.ego.r.source_t > self._last_r
                if fresh:
                    self._last_r = raw.ego.r.source_t
                    innovation = float(raw.ego.r.value-self._x[1]-self._x[2])
                    h = np.array([0.,1.,1.,0.,0.,0.])
                    variance = float(h @ self._p @ h+n.gyro_variance)
                    nis = innovation**2/variance
                    if nis > ekf.innovation_nis_limit:
                        self._clear_filter(); return result(False,'forecast_gyro_innovation_rejected')
                    self._x,self._p,k,j,_ = nuisance_gyro_update(self._x,self._p,innovation,n.gyro_variance)
                    current_cross = j @ current_cross
                    if raw.ego.r.source_t == raw.ay.source_t:
                        current_cross += k*n.gyro_ay_covariance
                    used = ('r',)
                    if force_source is not None:
                        self._guard.add(raw.ego.r.source_t,force_source,nis)
                        self._information_t = min(raw.ego.r.source_t,force_source)
                self._ay_noise_t = raw.ay.source_t; self._ay_noise_cross = current_cross
                self._previous_force,self._previous_speed,self._previous_variance = raw.ay,speed,n.ay_variance
                self._p = (self._p+self._p.T)/2
                joint = np.block([[self._p,current_cross[:,None]],[current_cross[None,:],np.array([[n.ay_variance]])]])
                if not np.isfinite(self._x).all() or not np.isfinite(joint).all() or np.linalg.eigvalsh(joint)[0] < -1e-10:
                    raise FloatingPointError('state/input joint covariance invalid')
                af = delta-atan2(self._x[0]+p.lf_m*self._x[1],speed)
                ar = -atan2(self._x[0]-p.lr_m*self._x[1],speed)
                ay_kinematic = raw.ay.value-self._x[4]-self._x[3]
                if (max(abs(af),abs(ar)) > ekf.max_tire_slip_rad
                    or abs(atan2(self._x[0],speed)) > ekf.max_sideslip_rad
                    or abs(ay_kinematic) > ekf.max_lateral_accel_mps2
                    or abs(self._x[3]) > 9.81*sin(cfg.max_gravity_rad)):
                    self._clear_filter(); return result(False,'state_outside_envelope')
                supported,model_reason,score = self._guard.status(raw.t)
                if not supported:
                    return result(False,model_reason)
                motion_reason = 'model_supported_motion'
                if (self._p[0,0] > ekf.variance_caps[0] or self._p[1,1] > ekf.variance_caps[1]
                    or self._p[3,3] > cfg.max_gravity_std_mps2**2):
                    return result(False,'joint_uncertainty_unqualified')
                # Diagnostic ONLY: original nominal force law. Never fuse it.
                nominal_force = (p.cf_n_per_rad*af+p.cr_n_per_rad*ar)/p.mass_kg
                nom_h = np.zeros(6)
                front = self._x[0]+p.lf_m*self._x[1]; rear = self._x[0]-p.lr_m*self._x[1]
                df = -speed/(speed*speed+front*front); dr = -speed/(speed*speed+rear*rear)
                nom_h[0] = (p.cf_n_per_rad*df+p.cr_n_per_rad*dr)/p.mass_kg
                nom_h[1] = (p.cf_n_per_rad*p.lf_m*df-p.cr_n_per_rad*p.lr_m*dr)/p.mass_kg
                nom_h[4] = 1.
                nominal_residual = float(raw.ay.value-self._x[4]-nominal_force)
                nominal_variance = float(n.ay_variance+nom_h @ self._p @ nom_h-2*nom_h @ current_cross+.05**2)
                nominal_status = ('inconsistent_with_nominal_front_force' if nominal_residual**2 > 9*nominal_variance
                                  else 'within_conditional_bound_not_verified')
                cc = np.array([[n.ay_variance,current_cross[3],current_cross[4]],
                    [current_cross[3],self._p[3,3],self._p[3,4]],
                    [current_cross[4],self._p[4,3],self._p[4,4]]])
                w = np.array([1.,-1.,-1.]); corrected_variance = float(w @ cc @ w)
                if corrected_variance < -1e-10:
                    raise FloatingPointError('correction covariance invalid')
                offset = float(self._x[3]+self._x[4])
                information = min(context.information_t,model.information_t,self._information_t)
                correction = DeclaredLateralCorrection(raw.frame_id,sample.m3_epoch,raw.coordinate_contract,
                    Signal(raw.ay.value-offset,True,raw.ay.source_t),Correction(True,offset,information),
                    'research-M3:force-balance-correlated-input/'+c.calibration_id)
                return result(True,'force_balance_tracking',correction,max(0.,corrected_variance),
                              tuple(tuple(map(float,row)) for row in cc))
        except (FloatingPointError,OverflowError,ValueError,np.linalg.LinAlgError):
            self._protocol_failed = True; self._clear_filter()
            return result(False,'numerical_failure_reset_required')
