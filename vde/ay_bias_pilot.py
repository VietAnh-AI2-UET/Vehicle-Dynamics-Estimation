"""Conditional AY-bias observer beside the accepted gyro/AX research pilot.

AY is only a measurement. Dynamics use nominal bicycle forces and steering;
no force-balance-derived correction is fused as an independent observation.
Static parameter/track nuisances retain covariance, while source-held speed
and steering noise are augmented states. No files, GT, simulator or M6.
"""
from collections import deque
from dataclasses import dataclass
from math import atan2, isfinite, radians

import numpy as np

from .backend_contract import validate_parameter_read
from .lateral_calibration import SensorBinding, provenance_ok
from .online_bias_pilot import BiasPilotEvidence, BiasPoint, OnlineBiasPilot, unknown


@dataclass(frozen=True)
class AyBiasConfig:
    min_speed_mps: float = 3.
    min_span_s: float = 3.
    min_ay_sources: int = 100
    min_wheel_sources: int = 100
    bias_walk_mps2_sqrt_s: float = .03
    gravity_walk_mps2_sqrt_s: float = .12
    vy_walk_mps_sqrt_s: float = .05
    yaw_walk_radps_sqrt_s: float = .001
    max_bias_std_mps2: float = .15
    max_prediction_s: float = 1.
    source_max_age_s: float = .03
    max_abs_bias_mps2: float = 1.
    max_gravity_mps2: float = 2.54
    max_slip_rad: float = .08
    max_specific_ay_mps2: float = 5.
    model_nis_mean_limit: float = 9.
    model_window_s: float = 1.
    structural_ratio_min: float = 1e-5

    def __post_init__(self):
        if any(not isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('finite positive AY-bias settings required')
        if any(type(v) is not int or v < 3 for v in (self.min_ay_sources, self.min_wheel_sources)):
            raise ValueError('distinct source counts required')


def nominal_signature(p):
    return (p.mass_kg, p.inertia_kgm2, p.lf_m, p.lr_m, p.cf_n_per_rad,
            p.cr_n_per_rad, p.steering_ratio)


@dataclass(frozen=True)
class AyModelEvidence:
    sensors: BiasPilotEvidence
    nominal_signature: tuple
    information_t: float
    valid_until_t: float
    provenance: str
    nominal_applicable: bool = True
    bank_only_projection: bool = True
    speed_wheel_noise_independent: bool = True
    parameter_relative_sigma: float = .03
    steering_sigma_handwheel_rad: float = radians(.1)
    ay_sigma_mps2: float = .05

    def valid_at(self, binding, t, nominal):
        return (self.sensors.valid_at(binding, t) and self.sensors.wheel_applicability is True
            and self.sensors.wheel_law == 'body_longitudinal_v_plus_minus_track_yaw'
            and self.nominal_signature == nominal_signature(nominal)
            and self.nominal_applicable is True and self.bank_only_projection is True
            and self.speed_wheel_noise_independent is True and provenance_ok(self.provenance)
            and all(isfinite(v) for v in (self.information_t, self.valid_until_t,
                self.parameter_relative_sigma, self.steering_sigma_handwheel_rad, self.ay_sigma_mps2))
            and self.information_t <= t <= self.valid_until_t
            and 0 < self.parameter_relative_sigma <= .1
            and self.steering_sigma_handwheel_rad > 0 and self.ay_sigma_mps2 > 0)


def bicycle_model(x, speed_measured, steer_measured, p):
    """x=[vy,r,g,bay,Cf_scale,Cr_scale,Iz_scale,track_error,n_v,n_swa]."""
    v = speed_measured - x[8]
    if v <= .5 or x[6] <= .5:
        raise ValueError('bicycle speed/inertia domain')
    steer = (steer_measured - x[9]) / p.steering_ratio
    front, rear = x[0] + p.lf_m * x[1], x[0] - p.lr_m * x[1]
    af, ar = steer - atan2(front, v), -atan2(rear, v)
    cf, cr, iz = p.cf_n_per_rad * x[4], p.cr_n_per_rad * x[5], p.inertia_kgm2 * x[6]
    ff, fr = cf * af, cr * ar
    ay, yaw_accel = (ff + fr) / p.mass_kg, (p.lf_m * ff - p.lr_m * fr) / iz
    f, a = np.zeros(10), np.zeros((10, 10))
    f[0], f[1] = ay - v * x[1] - x[2], yaw_accel
    df, dr = -cf * v / (v * v + front * front), -cr * v / (v * v + rear * rear)
    a[0, 0] = (df + dr) / p.mass_kg
    a[0, 1] = (p.lf_m * df - p.lr_m * dr) / p.mass_kg - v
    a[0, 2] = -1.
    a[1, 0] = (p.lf_m * df - p.lr_m * dr) / iz
    a[1, 1] = (p.lf_m ** 2 * df + p.lr_m ** 2 * dr) / iz
    a[0, 4], a[1, 4] = p.cf_n_per_rad * af / p.mass_kg, p.lf_m * p.cf_n_per_rad * af / iz
    a[0, 5], a[1, 5] = p.cr_n_per_rad * ar / p.mass_kg, -p.lr_m * p.cr_n_per_rad * ar / iz
    a[1, 6] = -yaw_accel / x[6]
    dvf, dvr = cf * front / (v * v + front * front), cr * rear / (v * v + rear * rear)
    a[0, 8], a[1, 8] = -(dvf + dvr) / p.mass_kg + x[1], -(p.lf_m * dvf - p.lr_m * dvr) / iz
    a[0, 9], a[1, 9] = -cf / (p.mass_kg * p.steering_ratio), -p.lf_m * cf / (iz * p.steering_ratio)
    h_ay = a[0].copy()
    h_ay[1], h_ay[2], h_ay[3], h_ay[8] = a[0, 1] + v, 0., 1., a[0, 8] - x[1]
    h_wheel = np.zeros(10)
    h_wheel[1], h_wheel[7] = 1. + x[7], x[1]
    z = np.array([ay + x[3], x[1] * (1. + x[7])])
    return f, a, z, np.vstack([h_ay, h_wheel]), (af, ar, ay)


def model_step(x, speed, steer, dt, nominal):
    eye = np.eye(10)
    k1, a1, *_ = bicycle_model(x, speed, steer, nominal)
    k2, a2, *_ = bicycle_model(x + dt / 2 * k1, speed, steer, nominal)
    d2 = a2 @ (eye + dt / 2 * a1)
    k3, a3, *_ = bicycle_model(x + dt / 2 * k2, speed, steer, nominal)
    d3 = a3 @ (eye + dt / 2 * d2)
    k4, a4, *_ = bicycle_model(x + dt * k3, speed, steer, nominal)
    d4 = a4 @ (eye + dt * d3)
    return x + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4), eye + dt / 6 * (a1 + 2 * d2 + 2 * d3 + d4)


def structural_information(speed, nominal):
    x = np.array([0., 0., 0., 0., 1., 1., 1., 0., 0., 0.])
    _, a, _, h, _ = bicycle_model(x, speed, 0., nominal)
    a = a[:4, :4]
    h = h[:, :4]
    a /= max(1., float(np.linalg.norm(a, 2)))
    o = np.vstack([h @ np.linalg.matrix_power(a, k) for k in range(4)])
    singular = np.linalg.svd(o, compute_uv=False)
    ratio = float(singular[-1] / singular[0])
    return int(np.sum(singular > singular[0] * 1e-10)), ratio


@dataclass(frozen=True)
class AyBiasResult:
    frame_id: object
    m3_epoch: int
    t: float
    clock_id: str
    accepted_biases: object
    ay_bias: BiasPoint
    reason: str
    source_updates: tuple
    information_rank: int
    information_ratio: float
    state: tuple | None
    covariance: tuple | None
    m6_locked: bool = True
    m6_updates: int = 0
    parameter_version: int = 0
    applied_to_m3: bool = False
    learning_allowed: bool = False
    uncertainty_scope: str = 'conditional_nominal_bicycle_and_bank_only_projection;shared_wheel_sources_not_independent_aid'


class AyBiasPilot:
    def __init__(self, settings, model_evidence, config=AyBiasConfig()):
        if not isinstance(model_evidence, AyModelEvidence):
            raise ValueError('declared AY model evidence required')
        self.settings, self.evidence, self.config = settings, model_evidence, config
        self.accepted = OnlineBiasPilot(model_evidence.sensors)
        self._last = self._epoch = None
        self._failed = False
        self._sources = {}
        self._clear_filter()

    def _clear_filter(self):
        self.x = self.p = self._inputs = None
        self._start = self._ay_source = self._wheel_source = self._last_information = None
        self._ay_count = self._wheel_count = 0
        self._nis = deque()
        self._last_support = None

    def _input_error(self, name, signal, t):
        if (signal is None or signal.valid is not True or signal.value is None or not isfinite(signal.value)
                or signal.source_t is None or not isfinite(signal.source_t)):
            return name + '_unavailable'
        if not 0 <= t - signal.source_t <= self.config.source_max_age_s + 1e-9:
            return name + '_source_future_or_stale'
        previous = self._sources.get(name)
        if previous and (signal.source_t < previous[0] or signal.source_t == previous[0] and signal.value != previous[1]):
            return name + '_source_relabel_or_reversal'
        self._sources[name] = (signal.source_t, signal.value)
        return None

    def step(self, sample, *, road_slope, clock_id, parameters):
        accepted = self.accepted.step(sample, road_slope=road_slope, clock_id=clock_id)
        raw, c, e, nominal = sample.raw, self.config, self.evidence, self.settings.nominal
        t, rank, ratio = raw.t, 0, 0.
        bias, reason, used = unknown('AY_information_warmup'), 'AY_information_warmup', ()
        def result():
            matrix = tuple(tuple(float(v) for v in row) for row in self.p) if self.p is not None else None
            return AyBiasResult(raw.frame_id, sample.m3_epoch, t, clock_id, accepted, bias, reason,
                used, rank, ratio, tuple(float(v) for v in self.x) if self.x is not None else None, matrix)
        binding = SensorBinding.from_sample(sample, clock_id)
        bad_protocol = (self._failed or binding != e.sensors.binding or not isfinite(t)
            or self._last is not None and (raw.frame_id.cycle_id != self._last[0] + 1 or abs(t - self._last[1] - .01) > 1e-9)
            or self._epoch is not None and sample.m3_epoch < self._epoch)
        self._last = (raw.frame_id.cycle_id, t)
        if self._epoch is not None and sample.m3_epoch != self._epoch:
            self._clear_filter(); self._sources.clear()
        self._epoch = sample.m3_epoch
        if bad_protocol:
            self._failed = True; self._clear_filter()
            reason = 'AY_protocol_or_identity_reset_required'; bias = unknown(reason)
            return result()
        try:
            validate_parameter_read(parameters, sample, clock_id, 'M6.nominal_only', nominal)
        except ValueError:
            self._clear_filter(); reason = 'AY_nominal_authority_or_parameter_contract_invalid'; bias = unknown(reason)
            return result()
        if (parameters.version != 0 or parameters.ratios != (nominal.cf_n_per_rad / nominal.mass_kg,
                nominal.cr_n_per_rad / nominal.mass_kg) or not e.valid_at(binding, t, nominal)):
            self._clear_filter(); reason = 'AY_model_noise_projection_evidence_missing_or_expired'; bias = unknown(reason)
            return result()
        signals = dict(ay=raw.ay, speed=raw.ego.v, steer=sample.steering_wheel_angle)
        signals.update({'wheel_' + str(i): w for i, w in enumerate(raw.ego.wheels or ())})
        errors = [self._input_error(name, s, t) for name, s in signals.items()]
        error = next((v for v in errors if v), None)
        if error or len(raw.ego.wheels or ()) != 4:
            self._clear_filter(); reason = error or 'AY_four_wheel_sources_required'; bias = unknown(reason)
            return result()
        fl, fr, rl, rr = (w.value for w in raw.ego.wheels)
        track = e.sensors.track_m
        wheel_yaw = ((fr - fl) + (rr - rl)) / (2 * track)
        if (raw.ego.v.value < c.min_speed_mps or abs((fl + fr + rl + rr) / 4 - raw.ego.v.value) > .15
                or abs((fr - fl - rr + rl) / track) > .12):
            self._clear_filter(); reason = 'AY_low_speed_or_wheel_model_domain'; bias = unknown(reason)
            return result()
        rank, ratio = structural_information(raw.ego.v.value, nominal)
        if rank < 4 or ratio < c.structural_ratio_min:
            self._clear_filter(); reason = 'AY_bicycle_information_rank_or_condition'; bias = unknown(reason)
            return result()
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                if self.x is None:
                    self.x = np.array([0., 0., 0., 0., 1., 1., 1., 0., 0., 0.])
                    s = e.parameter_relative_sigma
                    # Four static nuisances: diagonal bound dominates unknown cross terms.
                    self.p = np.diag([1., radians(20.) ** 2, 1., .5 ** 2,
                        4 * s ** 2, 4 * s ** 2, 4 * s ** 2,
                        4 * (e.sensors.track_sigma_m / track) ** 2, 0., 0.])
                    self._start = t
                else:
                    self.x, f = model_step(self.x, self._inputs[0].value, self._inputs[1].value, .01, nominal)
                    q = np.zeros(10)
                    q[:4] = np.array([c.vy_walk_mps_sqrt_s, c.yaw_walk_radps_sqrt_s,
                                     c.gravity_walk_mps2_sqrt_s, c.bias_walk_mps2_sqrt_s]) ** 2 * .01
                    self.p = f @ self.p @ f.T + np.diag(q)
                for slot, new, old, variance in ((8, raw.ego.v, self._inputs[0] if self._inputs else None,
                        e.sensors.speed_sigma_mps ** 2), (9, sample.steering_wheel_angle,
                        self._inputs[1] if self._inputs else None, e.steering_sigma_handwheel_rad ** 2)):
                    if old is None or new.source_t > old.source_t:
                        self.x[slot] = 0.
                        self.p[slot, :] = self.p[:, slot] = 0.
                        self.p[slot, slot] = variance
                self._inputs = (raw.ego.v, sample.steering_wheel_angle)
                _, _, predicted, h, envelope = bicycle_model(self.x, raw.ego.v.value, sample.steering_wheel_angle.value, nominal)
                af, ar, specific = envelope
                if max(abs(af), abs(ar)) > c.max_slip_rad or abs(specific) > c.max_specific_ay_mps2:
                    self._clear_filter(); reason = 'AY_nominal_linear_tire_envelope'; bias = unknown(reason)
                    return result()
                indices, measurements, variances, names = [], [], [], []
                if self._ay_source is None or raw.ay.source_t > self._ay_source:
                    if abs(t - raw.ay.source_t) > 1e-9:
                        raise ValueError('AY delayed new source requires out-of-sequence handling')
                    indices.append(0); measurements.append(raw.ay.value); variances.append(e.ay_sigma_mps2 ** 2); names.append('ay')
                wt = max(w.source_t for w in raw.ego.wheels)
                if (self._wheel_source is None or wt > self._wheel_source) and all(w.source_t == t for w in raw.ego.wheels):
                    indices.append(1); measurements.append(wheel_yaw)
                    variances.append(e.sensors.wheel_sigma_mps ** 2 / track ** 2); names.append('wheel_yaw')
                if indices:
                    hs = h[indices]
                    r = np.diag(variances)
                    innovation = np.array(measurements) - predicted[indices]
                    s = hs @ self.p @ hs.T + r
                    nis = float(innovation @ np.linalg.solve(s, innovation) / len(indices))
                    if nis > 100.:
                        reason = 'AY_measurement_outlier'; bias = unknown(reason)
                        return result()
                    self._nis.append((t, nis))
                    while self._nis and t - self._nis[0][0] > c.model_window_s:
                        self._nis.popleft()
                    if len(self._nis) >= 20 and t - self._nis[0][0] >= .8 and np.mean([v for _, v in self._nis]) > c.model_nis_mean_limit:
                        self._clear_filter(); reason = 'AY_model_innovation_inconsistent'; bias = unknown(reason)
                        return result()
                    k = np.linalg.solve(s, hs @ self.p).T
                    k[4:8, :] = 0.  # no tyre/inertia/geometry parameter updates
                    j = np.eye(10) - k @ hs
                    self.x += k @ innovation
                    self.p = j @ self.p @ j.T + k @ r @ k.T
                    self.p = (self.p + self.p.T) / 2
                    used = tuple(names)
                    if 'ay' in names: self._ay_source = raw.ay.source_t; self._ay_count += 1
                    if 'wheel_yaw' in names: self._wheel_source = wt; self._wheel_count += 1
                    if self._ay_source is not None and self._wheel_source is not None:
                        self._last_information = max(self._ay_source, self._wheel_source)
                        self._last_support = (('ay', self._ay_source), ('wheel_yaw', self._wheel_source),
                                              ('speed', raw.ego.v.source_t), ('steer', sample.steering_wheel_angle.source_t))
                if abs(self.x[3]) > c.max_abs_bias_mps2 or abs(self.x[2]) > c.max_gravity_mps2:
                    self._clear_filter(); reason = 'AY_bias_or_bank_model_domain'; bias = unknown(reason)
                    return result()
                ready = (t - self._start >= c.min_span_s and self._ay_count >= c.min_ay_sources
                         and self._wheel_count >= c.min_wheel_sources and self._last_information is not None)
                if not ready:
                    reason = 'AY_distinct_source_information_warmup'
                elif self.p[3, 3] > c.max_bias_std_mps2 ** 2:
                    reason = 'AY_bias_uncertainty_limit'
                else:
                    until = min(e.valid_until_t, e.sensors.valid_until_t, self._last_information + c.max_prediction_s)
                    if t > until:
                        reason = 'AY_information_expired'
                    else:
                        reason = 'AY_nominal_bicycle_bias_tracking'
                        bias = BiasPoint(float(self.x[3]), float(self.p[3, 3]), 'tracking' if used else 'prediction', reason,
                            self._last_information, min(e.information_t, e.sensors.information_t), until,
                            bool(used), self._last_support, (e.provenance, e.sensors.provenance,
                            'AY_measurement_only;parameter_nuisance_cross_covariance;not_for_M6_learning'))
                if not bias.available: bias = unknown(reason)
        except (FloatingPointError, np.linalg.LinAlgError, ValueError):
            self._clear_filter(); reason = 'AY_numerical_or_source_model_failure'; bias = unknown(reason)
        return result()
