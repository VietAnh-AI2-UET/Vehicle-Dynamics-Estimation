"""Opt-in M3 research runtime for a documented bank-only specific-force law.

Current A physics: vy_dot = F_y/m - vx*r - g_p; raw_ay = F_y/m + b_ay.
Thus a kinematic gravity residual is NOT an independent measurement. This
filter instead uses the two ORIGINAL IMU observations once in a joint model.
State: [vy, r, b_r, g_p, b_ay]. Calibrated biases are Schmidt nuisance states:
their means/variances are not renewed by road residuals; cross-covariances
with the active states are retained. Covariances are conditional, linearized
research quantities, not calibrated production confidence intervals.

No file/simulator/scoring imports. No general body-roll/grade estimator.
"""
from collections import deque
from dataclasses import dataclass
from math import asin, atan2, radians, sin, sqrt

import numpy as np

from .bias_removal import Signal, _finite_number, _signal_reason
from .excitation_adapter import DeclaredLateralCorrection
from .excitation_gate import Correction
from .lateral_calibration import CalibrationConfig, CalibrationState, SensorBinding, provenance_ok
from .parallel_startup import ParallelRobustRoadStateEstimator
from .road_tilt_observer import TiltConfig
from .state_estimator import bicycle_dynamics


@dataclass(frozen=True)
class ImuNoiseEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    gyro_variance: float
    ay_variance: float
    gyro_ay_covariance: float
    temporal_model: str
    provenance: str

    def valid_at(self, binding, t):
        values = (self.information_t, self.valid_until_t, self.gyro_variance,
                  self.ay_variance, self.gyro_ay_covariance)
        return (self.binding == binding and all(_finite_number(v) for v in values)
                and self.information_t <= t <= self.valid_until_t
                and self.gyro_variance > 0 and self.ay_variance > 0
                and self.gyro_ay_covariance**2 < self.gyro_variance*self.ay_variance
                and self.temporal_model == 'white_distinct_source_times'
                and provenance_ok(self.provenance))


@dataclass(frozen=True)
class GravityProjectionEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    sensor_law: str
    approved: bool
    provenance: str

    def valid_at(self, binding, t):
        return (self.binding == binding and self.approved is True
                and all(_finite_number(v) for v in (self.information_t, self.valid_until_t))
                and self.information_t <= t <= self.valid_until_t
                and self.sensor_law == 'bank_only_specific_force_matches_lateral_force_gravity'
                and provenance_ok(self.provenance))


@dataclass(frozen=True)
class BankM3Config:
    gyro_bias_prior_sigma: float = radians(.05)
    ay_bias_prior_sigma: float = .05
    gravity_process_density: float = .04
    force_model_std: float = .05
    launch_speed_samples: int = 31
    launch_speed_span_s: float = .6
    launch_accel_upper_mps2: float = .5
    launch_settle_s: float = .5
    max_gravity_std_mps2: float = .15
    max_gravity_rad: float = radians(15.)
    use_bank_force: bool = True
    guard_motion: bool = True

    def __post_init__(self):
        for name, v in vars(self).items():
            if name in ('use_bank_force', 'guard_motion'):
                if type(v) is not bool:
                    raise ValueError('explicit ablation boolean required')
            elif name == 'launch_speed_samples':
                if type(v) is not int or not 3 <= v <= 101:
                    raise ValueError('bounded distinct speed sample count required')
            elif not _finite_number(v) or v <= 0:
                raise ValueError('positive finite research settings required')


@dataclass(frozen=True)
class M3CalibrationFrame:
    frame_id: object
    m3_epoch: int
    t: float
    binding: SensorBinding
    certificate: object
    yaw_certificate: object
    noise: ImuNoiseEvidence
    projection: GravityProjectionEvidence
    information_t: float
    valid_until_t: float


def calibration_frame(sample, clock_id, road, noise, projection):
    """Validate actual lifecycle/identity/evidence before M3 can consume it.

    A bare corrected-ay/tilt value is intentionally insufficient: it lacks
    the joint covariance and original-observation consumption history.
    """
    raw = sample.raw
    binding = SensorBinding.from_sample(sample, clock_id)
    if not isinstance(noise, ImuNoiseEvidence) or not noise.valid_at(binding, raw.t):
        return None, 'imu_noise_evidence_unavailable_or_incompatible'
    if not isinstance(projection, GravityProjectionEvidence) or not projection.valid_at(binding, raw.t):
        return None, 'gravity_projection_evidence_unavailable_or_incompatible'
    if all(isinstance(s, Signal) and _finite_number(s.source_t) for s in (raw.ay, raw.ego.r)):
        if max(noise.information_t, projection.information_t) > min(raw.ay.source_t, raw.ego.r.source_t):
            return None, 'evidence_not_effective_at_raw_source_time'
    cal = road.calibration
    if cal.frame_id != raw.frame_id or cal.m3_epoch != sample.m3_epoch or cal.t != raw.t:
        return None, 'calibration_qualification_frame_mismatch'
    c, y = cal.certificate, road.yaw_calibration
    if c is None or cal.state is not CalibrationState.READY:
        return None, 'ay_calibration_' + cal.state.value
    if y is None:
        return None, 'yaw_calibration_unavailable'
    for name, cert in (('ay', c), ('yaw', y)):
        b = cert.bias
        if (cert.binding != binding or not provenance_ok(cert.provenance)
                or not isinstance(cert.calibration_id, str) or not cert.calibration_id.strip()
                or not isinstance(b, Signal) or b.valid is not True
                or not all(_finite_number(v) for v in
                           (b.value, b.source_t, cert.information_t, cert.valid_until_t))
                or not 0 <= cert.information_t <= b.source_t <= raw.t <= cert.valid_until_t):
            return None, name + '_certificate_binding_time_or_validity_invalid'
    if (not all(_finite_number(v) for v in
                (c.issued_t, c.support_start_t, c.support_end_t, c.level_information_t))
            or not c.level_information_t <= c.support_start_t <= c.support_end_t <= c.issued_t <= raw.t
            or c.bias.source_t != c.support_end_t or c.information_t > c.support_start_t
            or c.first_frame.session_id != binding.session_id or c.last_frame.session_id != binding.session_id
            or c.first_frame.sensor_epoch != binding.sensor_epoch or c.last_frame.sensor_epoch != binding.sensor_epoch
            or c.first_frame.cycle_id > c.last_frame.cycle_id or c.last_frame.cycle_id > raw.frame_id.cycle_id):
        return None, 'ay_certificate_support_invalid'
    return M3CalibrationFrame(raw.frame_id, sample.m3_epoch, raw.t, binding, c, y, noise, projection,
        min(c.information_t, y.information_t, noise.information_t, projection.information_t),
        min(c.valid_until_t, y.valid_until_t, noise.valid_until_t, projection.valid_until_t)), 'contract_ready'


class LaunchGuard:
    """Independent speed/standstill history, never a quasi-steady vy claim."""
    def __init__(self, config, noise, min_speed):
        self.config, self.noise, self.min_speed = config, noise, min_speed
        self.samples = deque(maxlen=config.launch_speed_samples)
        self.since = None

    def update(self, sample):
        raw, cfg = sample.raw, self.config
        v, stopped = raw.ego.v, raw.ego.standstill
        if (_signal_reason('v', v, raw.t, .025) is not None
                or _signal_reason('standstill', stopped, raw.t, .025) is not None
                or type(stopped.value) is not bool or stopped.value is not False or v.value < self.min_speed):
            self.samples.clear()
            self.since = None
            return False, 'launch_guard_stopped_low_speed_or_unavailable'
        if not cfg.guard_motion:
            return True, 'unguarded_ablation'
        if not self.samples or v.source_t > self.samples[-1].source_t:
            self.samples.append(v)
        if (len(self.samples) < cfg.launch_speed_samples
                or self.samples[-1].source_t-self.samples[0].source_t < cfg.launch_speed_span_s-1e-9):
            return False, 'launch_guard_speed_window'
        ts = np.array([s.source_t for s in self.samples]); ts -= ts.mean()
        slope = float(ts @ np.array([s.value for s in self.samples]) / (ts @ ts))
        n = self.noise
        bound = n.speed_sigma_mps * sqrt((1+n.correlation_bound)/(1-n.correlation_bound)/(ts @ ts))
        if abs(slope) + 3*bound > cfg.launch_accel_upper_mps2:
            self.since = None
            return False, 'launch_guard_acceleration'
        if self.since is None:
            self.since = v.source_t
        return (v.source_t-self.since >= cfg.launch_settle_s-1e-9,
                'launch_guard_settling' if v.source_t-self.since < cfg.launch_settle_s-1e-9 else 'motion_ready')


def joint_dynamics(x, speed, steer, nominal, bank=True):
    f3, a3, envelope = bicycle_dynamics(x[:3], speed, steer, nominal)
    f = np.zeros(5); f[:3] = f3
    a = np.zeros((5, 5)); a[:3, :3] = a3
    if bank:
        f[0] -= x[3]
        a[0, 3] = -1.
    return f, a, envelope


def joint_step(x, speed, steer, dt, nominal, bank=True):
    eye = np.eye(5)
    k1, a1, _ = joint_dynamics(x, speed, steer, nominal, bank)
    k2, a2, _ = joint_dynamics(x+dt/2*k1, speed, steer, nominal, bank)
    d2 = a2 @ (eye+dt/2*a1)
    k3, a3, _ = joint_dynamics(x+dt/2*k2, speed, steer, nominal, bank)
    d3 = a3 @ (eye+dt/2*d2)
    k4, a4, _ = joint_dynamics(x+dt*k3, speed, steer, nominal, bank)
    d4 = a4 @ (eye+dt*d3)
    return x+dt/6*(k1+2*k2+2*k3+k4), eye+dt/6*(a1+2*d2+2*d3+d4)


def imu_model(x, speed, steer, nominal):
    f, a, _ = bicycle_dynamics(x[:3], speed, steer, nominal)
    # Specific force: g cancels between acceleration and sensor projection.
    z = np.array([x[1]+x[2], f[0]+speed*x[1]+x[4]])
    h = np.array([[0., 1., 1., 0., 0.], [a[0, 0], a[0, 1]+speed, 0., 0., 1.]])
    return z, h


def schmidt_update(x, p, innovation, h, r):
    """Joseph form with nuisance gain rows zero; preserve all cross terms."""
    s = h @ p @ h.T + r
    k = np.linalg.solve(s, h @ p).T
    k[[2, 4], :] = 0.
    residual = np.eye(5)-k @ h
    updated = residual @ p @ residual.T + k @ r @ k.T
    return x+k @ innovation, (updated+updated.T)/2, k, residual, s


@dataclass(frozen=True)
class BankM3Result:
    frame_id: object
    m3_epoch: int
    t: float
    clock_id: str
    valid: bool
    reason: str
    contract_reason: str
    motion_reason: str
    vy_mps: float | None = None
    beta_rad: float | None = None
    yaw_rate_radps: float | None = None
    bank_rad: float | None = None
    gravity_mps2: float | None = None
    ay_bias: Signal | None = None
    gyro_bias: Signal | None = None
    corrected_ay: DeclaredLateralCorrection | None = None
    corrected_ay_variance: float | None = None
    correction_joint_covariance: tuple | None = None  # raw ay noise, gravity, ay bias
    state: tuple | None = None
    covariance: tuple | None = None
    imu_updates: tuple = ()
    information_t: float | None = None
    gravity_information_t: float | None = None
    valid_until_t: float | None = None
    calibration_id: str | None = None
    calibration_information_t: float | None = None
    calibration_support_end_t: float | None = None
    provenance: tuple = ()
    nis: float | None = None


class BankAwareM3Runtime:
    """Calibration producer -> validated contract -> joint M3, serial 100 Hz.

    The unchanged B2 producer owns expiry/revocation and original yaw/ay
    certificates. Its kinematic gravity/ay_corr is NEVER fed into this M3.
    This research API intentionally does not change the baseline Online API.
    """
    def __init__(self, settings, startup_noise, config=BankM3Config()):
        self.settings, self.startup_noise, self.config = settings, startup_noise, config
        self.calibration = ParallelRobustRoadStateEstimator(
            CalibrationConfig(settings.initializer.gate), settings.initializer,
            TiltConfig(settings.nominal.steering_ratio), startup_noise)
        self._binding = self._stamp = self._m3_epoch = None
        self._protocol_failed = False
        self._clear_filter()

    def _clear_filter(self):
        self._x = self._p = self._token = self._previous_control = None
        self._sources = {}
        self._updates = 0
        self._first_info = self._information_t = self._gravity_info = None
        self._ay_noise_t = None
        self._ay_noise_cross = np.zeros(5)
        self._guard = LaunchGuard(self.config, self.startup_noise, self.settings.ekf.min_speed_mps)

    def revoke_calibration(self, reason):
        self.calibration.revoke_calibration(reason)
        self._clear_filter()

    def request_recalibration(self):
        self.calibration.request_recalibration()
        self._clear_filter()

    def step(self, sample, *, clock_id, level_evidence=None, imu_noise=None, projection=None):
        raw, cfg, ekf = sample.raw, self.config, self.settings.ekf
        binding = SensorBinding.from_sample(sample, clock_id)
        contract_reason = 'contract_unchecked'; motion_reason = 'motion_unchecked'
        context = None; updates = (); nis = None

        def result(valid, reason, correction=None, variance=None, correction_cov=None):
            c = context.certificate if context else None
            y = context.yaw_certificate if context else None
            public_gravity = valid and cfg.use_bank_force
            provenance = (c.provenance, y.provenance, context.noise.provenance,
                          context.projection.provenance) if context else ()
            return BankM3Result(raw.frame_id, sample.m3_epoch, raw.t, clock_id, valid, reason,
                contract_reason, motion_reason,
                float(self._x[0]) if valid else None,
                atan2(self._x[0], raw.ego.v.value) if valid else None,
                float(self._x[1]) if valid else None,
                asin(self._x[3]/9.81) if public_gravity else None,
                float(self._x[3]) if public_gravity else None,
                c.bias if c else None, y.bias if y else None, correction, variance, correction_cov,
                tuple(map(float, self._x)) if self._x is not None else None,
                tuple(tuple(map(float, row)) for row in self._p) if self._p is not None else None,
                updates, self._information_t, self._gravity_info,
                context.valid_until_t if context else None, c.calibration_id if c else None,
                c.information_t if c else None, c.support_end_t if c else None, provenance, nis)

        if binding != self._binding:
            if (raw.frame_id.cycle_id != 0 or self._binding is not None
                    and binding.session_id == self._binding.session_id
                    and binding.sensor_epoch <= self._binding.sensor_epoch):
                self._protocol_failed = True
            else:
                self._protocol_failed = False
                self._stamp = None
                self._clear_filter()
            self._binding = binding
        if (self._protocol_failed or not _finite_number(raw.t) or raw.ego.t != raw.t
                or type(sample.m3_epoch) is not int or sample.m3_epoch < 0
                or self._stamp is not None and (raw.frame_id.cycle_id != self._stamp[0]+1
                    or abs(raw.t-self._stamp[1]-.01) > ekf.timestamp_tolerance_s)):
            self._protocol_failed = True
            self._clear_filter()
            return result(False, 'protocol_reset_required')
        self._stamp = (raw.frame_id.cycle_id, raw.t)
        if self._m3_epoch is not None and sample.m3_epoch != self._m3_epoch:
            if sample.m3_epoch <= self._m3_epoch:
                self._protocol_failed = True
                return result(False, 'm3_epoch_must_advance')
            self._clear_filter()
        self._m3_epoch = sample.m3_epoch
        assumptions = self.settings.assumptions
        if (raw.coordinate_contract != ekf.coordinate_contract
                or not all(getattr(assumptions, name) is True for name in
                           ('calibrated_steering', 'body_aligned_gyro', 'longitudinal_speed_at_cog',
                            'nominal_parameters_applicable'))):
            self._clear_filter()
            return result(False, 'nonplanar_model_assumptions_unconfirmed')
        road = self.calibration.update(sample, clock_id=clock_id, level_evidence=level_evidence)
        context, contract_reason = calibration_frame(sample, clock_id, road, imu_noise, projection)
        if context is None:
            self._clear_filter()
            return result(False, contract_reason)
        # A certificate is an immutable prior; no same-ID refresh/rewriting.
        token = (context.certificate, context.yaw_certificate)
        if self._token is not None and token != self._token:
            self._clear_filter()
            return result(False, 'calibration_change_requires_new_acquisition')
        self._token = token
        controls = {'v': raw.ego.v, 'steer': sample.steering_wheel_angle,
                    'r': raw.ego.r, 'ay': raw.ay}
        for name, s in controls.items():
            why = _signal_reason(name, s, raw.t, ekf.control_max_age_s, self._sources.get(name))
            if why is not None:
                self._clear_filter()
                return result(False, name + ':' + why.value)
        for name, s in controls.items():
            self._sources[name] = (s.source_t, s.value)
        ready, motion_reason = self._guard.update(sample)
        if not ready:
            self._x = self._p = self._previous_control = None
            self._updates = 0; self._first_info = self._information_t = self._gravity_info = None
            self._ay_noise_cross = np.zeros(5); self._ay_noise_t = None
            return result(False, motion_reason)
        v = raw.ego.v.value; delta = sample.steering_wheel_angle.value/self.settings.nominal.steering_ratio
        if v > ekf.max_speed_mps or abs(delta) > ekf.max_road_steer_rad:
            self._clear_filter()
            return result(False, 'control_outside_envelope')
        c, y = context.certificate, context.yaw_certificate
        if self._x is None:
            self._x = np.array([0., 0., y.bias.value, 0., c.bias.value])
            self._p = np.zeros((5, 5))
            self._p[:2, :2] = np.asarray(ekf.initial_covariance)[:2, :2]
            # 2*diag dominates every admissible unknown 2-bias cross covariance.
            # This is an upper envelope, NOT an independence assumption.
            self._p[2, 2] = 2*cfg.gyro_bias_prior_sigma**2
            self._p[4, 4] = 2*cfg.ay_bias_prior_sigma**2
            self._p[3, 3] = (9.81*sin(cfg.max_gravity_rad)/3)**2
            self._consumed = {'r': y.bias.source_t, 'ay': c.support_end_t}
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                if self._previous_control is not None:
                    self._x, phi = joint_step(self._x, *self._previous_control, .01,
                                              self.settings.nominal, cfg.use_bank_force)
                    self._p = phi @ self._p @ phi.T
                    self._ay_noise_cross = phi @ self._ay_noise_cross
                    self._p += np.diag([*ekf.process_spectral_density[:2], 0., cfg.gravity_process_density, 0.])*.01
                z, h = imu_model(self._x, v, delta, self.settings.nominal)
                fresh = [i for i, name in enumerate(('r', 'ay'))
                         if controls[name].source_t > self._consumed[name]
                         and abs(controls[name].source_t-raw.t) <= ekf.timestamp_tolerance_s
                         and controls[name].source_t > (y.bias.source_t if name == 'r' else c.support_end_t)]
                noise = context.noise
                raw_r = np.array([[noise.gyro_variance, noise.gyro_ay_covariance],
                                  [noise.gyro_ay_covariance, noise.ay_variance]])
                r = raw_r + np.diag([0., cfg.force_model_std**2])
                for i in fresh:
                    name = ('r', 'ay')[i]; self._consumed[name] = controls[name].source_t
                if fresh:
                    innovation = np.array([controls[('r', 'ay')[i]].value-z[i] for i in fresh])
                    hh = h[fresh]; rr = r[np.ix_(fresh, fresh)]
                    ss = hh @ self._p @ hh.T + rr
                    nis = float(innovation @ np.linalg.solve(ss, innovation))
                    if nis <= ekf.innovation_nis_limit:
                        self._x, self._p, k, residual, _ = schmidt_update(self._x, self._p, innovation, hh, rr)
                        self._ay_noise_cross = residual @ self._ay_noise_cross
                        updates = tuple(('r', 'ay')[i] for i in fresh)
                        if 1 in fresh:
                            self._ay_noise_t = raw.ay.source_t
                            self._ay_noise_cross = k @ raw_r[fresh, 1]
                        if len(fresh) == 2:
                            if (self._information_t is not None
                                    and raw.t-self._information_t > ekf.information_max_age_s+1e-9):
                                self._updates = 0
                                self._first_info = None
                            self._updates += 1
                            self._information_t = self._gravity_info = min(raw.ay.source_t, raw.ego.r.source_t)
                            if self._first_info is None:
                                self._first_info = self._information_t
                    else:
                        self._previous_control = (v, delta)
                        return result(False, 'joint_imu_innovation_rejected')
                self._p = (self._p+self._p.T)/2
                if not np.isfinite(self._x).all() or not np.isfinite(self._p).all() or np.linalg.eigvalsh(self._p)[0] < -1e-10:
                    raise FloatingPointError('joint covariance/state invalid')
                _, _, (af, ar, force) = joint_dynamics(self._x, v, delta, self.settings.nominal, cfg.use_bank_force)
                lateral_ay = force-(self._x[3] if cfg.use_bank_force else 0.)
                self._previous_control = (v, delta)
                if (max(abs(af), abs(ar)) > ekf.max_tire_slip_rad
                        or abs(atan2(self._x[0], v)) > ekf.max_sideslip_rad
                        or abs(lateral_ay) > ekf.max_lateral_accel_mps2
                        or abs(self._x[3]) > 9.81*sin(cfg.max_gravity_rad)):
                    self._updates = 0; self._first_info = self._information_t = self._gravity_info = None
                    return result(False, 'state_outside_envelope')
                qualified = (self._updates >= ekf.min_yaw_updates and self._information_t is not None
                    and raw.t-self._information_t <= ekf.information_max_age_s+1e-9
                    and self._information_t-self._first_info >= ekf.min_information_span_s-1e-9)
                if not qualified:
                    return result(False, 'joint_information_warmup_or_stale')
                if (self._p[0, 0] > ekf.variance_caps[0] or self._p[1, 1] > ekf.variance_caps[1]
                        or cfg.use_bank_force and self._p[3, 3] > cfg.max_gravity_std_mps2**2):
                    return result(False, 'joint_uncertainty_unqualified')
                correction = variance = correction_cov = None
                if cfg.use_bank_force:
                    cross = self._ay_noise_cross if self._ay_noise_t == raw.ay.source_t else np.zeros(5)
                    cc = np.array([[noise.ay_variance, cross[3], cross[4]],
                                   [cross[3], self._p[3, 3], self._p[3, 4]],
                                   [cross[4], self._p[4, 3], self._p[4, 4]]])
                    if np.linalg.eigvalsh(cc)[0] < -1e-10:
                        raise FloatingPointError('raw/correction joint covariance invalid')
                    w = np.array([1., -1., -1.]); variance = float(w @ cc @ w)
                    offset = float(self._x[3]+self._x[4])
                    correction = DeclaredLateralCorrection(raw.frame_id, sample.m3_epoch, raw.coordinate_contract,
                        Signal(raw.ay.value-offset, True, raw.ay.source_t),
                        Correction(True, offset, min(context.information_t, self._gravity_info)),
                        'research-M3:joint-raw-IMU-correlated-correction/'+c.calibration_id)
                    correction_cov = tuple(tuple(map(float, row)) for row in cc)
                return result(True, 'joint_bank_tracking' if cfg.use_bank_force else 'planar_force_ablation',
                              correction, variance, correction_cov)
        except (FloatingPointError, OverflowError, ValueError, np.linalg.LinAlgError):
            self._protocol_failed = True
            self._clear_filter()
            return result(False, 'numerical_failure_reset_required')
