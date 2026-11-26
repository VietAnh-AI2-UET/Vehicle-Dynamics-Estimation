"""Conditional online bias pilot; no M3 feedback, M6, files or reference inputs.

Gyro bias uses coincident wheel/gyro sources or a zero-yaw standstill
constraint. A fixed track-error nuisance keeps its cross covariance.
AX uses a speed/bias KF with augmented held AX/slope noise. A held noise
draw is never treated as a new independent input. These channels must not
be fused back into their source estimator as independent measurements.
"""
from dataclasses import dataclass
from math import atan, isfinite, radians, sin

import numpy as np

from .lateral_calibration import SensorBinding, provenance_ok


@dataclass(frozen=True)
class BiasPilotConfig:
    gyro_walk_radps_sqrt_s: float = radians(.12)
    ax_walk_mps2_sqrt_s: float = .015
    source_max_age_s: float = .03
    max_prediction_s: float = 2.
    standstill_dwell_s: float = .3
    standstill_speed_mps: float = .15
    gyro_min_count: int = 21
    gyro_min_span_s: float = .2
    gyro_std_cap_radps: float = radians(.15)
    ax_min_span_s: float = 2.
    ax_min_speed_count: int = 50
    ax_std_cap_mps2: float = .06
    max_ax_yaw_radps: float = .04
    wheel_yaw_gate_tau_s: float = .3
    max_ax_steer_rad: float = .015
    speed_agreement_mps: float = .15
    axle_yaw_agreement_radps: float = .12
    max_grade_step_rad: float = .02
    grade_settle_s: float = 1.

    def __post_init__(self):
        for name, value in vars(self).items():
            if not isfinite(value) or value <= 0:
                raise ValueError('finite positive bias-pilot configuration required')
            if name in ('gyro_min_count', 'ax_min_speed_count') and (type(value) is not int or value < 3):
                raise ValueError('distinct-source count required')


@dataclass(frozen=True)
class BiasPilotEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    provenance: str
    track_m: float = 1.6
    track_sigma_m: float = .016
    steering_ratio: float = 15.
    speed_sigma_mps: float = .1 / 3.6
    wheel_sigma_mps: float = .1 / 3.6
    gyro_sigma_radps: float = radians(.05)
    ax_sigma_mps2: float = .05
    slope_sigma_pct: float = .5
    wheel_law: str = 'body_longitudinal_v_plus_minus_track_yaw'
    wheel_applicability: bool = True
    grade_independent_of_ax: bool = True
    longitudinal_projection: str = 'grade_only_no_body_pitch'
    temporal_model: str = 'white_distinct_source_times'

    def valid_at(self, binding, t):
        numeric = (self.information_t, self.valid_until_t, self.track_m, self.track_sigma_m, self.steering_ratio,
                   self.speed_sigma_mps, self.wheel_sigma_mps, self.gyro_sigma_radps,
                   self.ax_sigma_mps2, self.slope_sigma_pct)
        return (binding == self.binding and all(isfinite(v) for v in numeric)
                and all(v > 0 for v in numeric[2:]) and self.information_t <= t <= self.valid_until_t
                and provenance_ok(self.provenance) and self.temporal_model == 'white_distinct_source_times')


@dataclass(frozen=True)
class BiasPoint:
    value: float | None
    variance: float | None
    quality: str
    reason: str
    source_t: float | None = None
    information_t: float | None = None
    valid_until_t: float | None = None
    updated: bool = False
    support: tuple = ()
    evidence: tuple = ()

    @property
    def available(self):
        return self.value is not None

    def __post_init__(self):
        if not self.reason:
            raise ValueError('explicit bias reason required')
        if self.available:
            if (self.quality == 'unavailable' or not self.support or not self.evidence
                    or any(v is None or not isfinite(v) for v in (self.value, self.variance,
                        self.source_t, self.information_t, self.valid_until_t))
                    or self.variance < 0 or not self.information_t <= self.source_t <= self.valid_until_t):
                raise ValueError('bias point needs covariance, original support and finite lease')
        elif self.variance is not None or self.quality != 'unavailable' or self.updated:
            raise ValueError('unknown bias cannot publish uncertainty or an update')


def unknown(reason):
    return BiasPoint(None, None, 'unavailable', reason)


@dataclass(frozen=True)
class OnlineBiasResult:
    frame_id: object
    m3_epoch: int
    t: float
    clock_id: str
    yaw_bias: BiasPoint
    ax_bias: BiasPoint
    ay_bias: BiasPoint
    gyro_updates: int
    ax_speed_updates: int
    gyro_covariance: tuple | None
    ax_covariance: tuple | None
    parameter_version: int = 0
    m6_locked: bool = True
    m6_updates: int = 0
    learning_allowed: bool = False
    applied_to_m3: bool = False
    uncertainty_scope: str = 'conditional_on_declared_sensor_laws;shared-source_not_independent_aid'


def covariance_update(x, p, innovation, h, variance, frozen_indices=()):
    s = float(h @ p @ h + variance)
    gain = p @ h / s
    gain[list(frozen_indices)] = 0.
    j = np.eye(len(x)) - np.outer(gain, h)
    pp = j @ p @ j.T + np.outer(gain, gain) * variance
    return x + gain * innovation, (pp + pp.T) / 2, s


class OnlineBiasPilot:
    def __init__(self, evidence, config=BiasPilotConfig()):
        if not isinstance(evidence, BiasPilotEvidence):
            raise ValueError('explicit evidence required')
        self.evidence, self.config = evidence, config
        self._last = self._epoch = None
        self._failed = False
        self._reset_estimators()

    def _reset_estimators(self):
        self._sources = {}
        self._still_since = None
        self._br_x = np.zeros(2)
        self._br_p = np.diag([radians(2.) ** 2, (self.evidence.track_sigma_m / self.evidence.track_m) ** 2])
        self._br_count = 0
        self._br_start = self._br_source = self._br_support = None
        self._ax_x = self._ax_p = self._ax_inputs = None
        self._ax_count = 0
        self._ax_start = self._ax_source = self._ax_support = self._ax_last_speed = None
        self._ax_prior = None
        self._grade_previous = None
        self._grade_block_until = -1.
        self._wheel_gate_yaw = self._wheel_gate_source = None
        self._ax_previously_qualified = False

    def _check(self, name, signal, t):
        if signal is None or signal.valid is not True or signal.value is None:
            return name + '_unavailable'
        if (not isfinite(signal.value) or signal.source_t is None or not isfinite(signal.source_t)
                or signal.source_t > t + 1e-9 or t - signal.source_t > self.config.source_max_age_s + 1e-9):
            return name + '_source_future_or_stale'
        old = self._sources.get(name)
        if old and (signal.source_t < old[0] or signal.source_t == old[0] and signal.value != old[1]):
            return name + '_source_relabel_or_reversal'
        self._sources[name] = (signal.source_t, signal.value)
        return None

    def _point(self, value, variance, source, support, t, updated, ready, cap, reason):
        if not ready or source is None:
            return unknown('bias_information_warmup')
        until = min(self.evidence.valid_until_t, source + self.config.max_prediction_s)
        if t > until + 1e-9:
            return unknown('bias_prediction_lease_expired')
        if variance > cap ** 2:
            return unknown('bias_uncertainty_limit')
        return BiasPoint(float(value), float(variance), 'tracking' if updated else 'prediction', reason,
            source, min(source, self.evidence.information_t), until, updated, support,
            (self.evidence.provenance, 'online-bias-pilot:not_applied_to_M3;not_for_M6_learning'))

    def _gyro(self, sample, bad, wheel_yaw, wheel_ok, stationary, dt):
        c, e, raw = self.config, self.evidence, sample.raw
        self._br_p[0, 0] += c.gyro_walk_radps_sqrt_s ** 2 * dt
        r = raw.ego.r
        if bad.get('gyro'):
            return unknown(bad['gyro'])
        wheel_error = next((v for k, v in bad.items() if k.startswith('wheel_') and v), None)
        if wheel_error:
            return unknown(wheel_error)
        if not e.wheel_applicability or e.wheel_law != 'body_longitudinal_v_plus_minus_track_yaw':
            return unknown('yaw_aid_applicability_missing')
        support = None
        if stationary:
            z, wheel_value, variance = r.value, 0., e.gyro_sigma_radps ** 2
            support = (('gyro', r.source_t), ('zero_yaw_standstill', raw.ego.standstill.source_t))
        elif wheel_ok and all(w.source_t == r.source_t for w in raw.ego.wheels):
            z, wheel_value = r.value - wheel_yaw, wheel_yaw
            variance = e.gyro_sigma_radps ** 2 + e.wheel_sigma_mps ** 2 / e.track_m ** 2
            support = (('gyro', r.source_t),) + tuple(('wheel_' + str(i), w.source_t) for i, w in enumerate(raw.ego.wheels))
        updated = False
        if support is not None and (self._br_source is None or r.source_t > self._br_source):
            h = np.array([1., -wheel_value])
            innovation = float(z - h @ self._br_x)
            s = float(h @ self._br_p @ h + variance)
            if abs(innovation) <= max(6 * np.sqrt(s), radians(2.)):
                self._br_x, self._br_p, _ = covariance_update(self._br_x, self._br_p, innovation, h, variance, (1,))
                self._br_source, self._br_support = r.source_t, support
                if self._br_start is None:
                    self._br_start = r.source_t
                self._br_count += 1
                updated = True
            else:
                return unknown('gyro_aid_outlier')
        ready = (self._br_count >= c.gyro_min_count and self._br_start is not None
                 and self._br_source - self._br_start >= c.gyro_min_span_s - 1e-9)
        return self._point(self._br_x[0], self._br_p[0, 0], self._br_source, self._br_support,
            raw.t, updated, ready, c.gyro_std_cap_radps,
            ('yaw_aid_unavailable_finite_prediction' if support is None else
             'gyro_minus_wheel_yaw' if not stationary else 'zero_yaw_standstill_update'))

    def _pause_ax(self, dt):
        if self._ax_x is not None:
            self._ax_prior = (float(self._ax_x[1]), float(self._ax_p[1, 1]))
        if self._ax_prior is not None:
            self._ax_prior = (self._ax_prior[0], self._ax_prior[1] + self.config.ax_walk_mps2_sqrt_s ** 2 * dt)
        self._ax_x = self._ax_p = self._ax_inputs = None
        self._ax_start = None
        self._ax_count = 0

    def _ax(self, sample, slope, bad, wheel_yaw, wheel_ok, dt):
        c, e, raw = self.config, self.evidence, sample.raw
        if e.wheel_applicability is not True or e.wheel_law != 'body_longitudinal_v_plus_minus_track_yaw':
            self._pause_ax(dt)
            return unknown('wheel_model_domain_evidence_missing')
        if not e.grade_independent_of_ax or e.longitudinal_projection != 'grade_only_no_body_pitch':
            self._pause_ax(dt)
            return unknown('independent_grade_or_projection_evidence_missing')
        error = next((bad[k] for k in ('ax', 'speed', 'slope', 'steer') if bad.get(k)), None)
        error = error or next((v for k, v in bad.items() if k.startswith('wheel_') and v), None)
        if error:
            self._pause_ax(dt)
            return unknown(error)
        angle = atan(slope.value / 100.)
        if self._grade_previous is not None and slope.source_t > self._grade_previous[0]:
            if abs(angle - self._grade_previous[1]) > c.max_grade_step_rad:
                self._grade_block_until = raw.t + c.grade_settle_s
        self._grade_previous = (slope.source_t, angle)
        allowed = (wheel_ok and self._wheel_gate_yaw is not None and abs(self._wheel_gate_yaw) <= c.max_ax_yaw_radps
                   and abs(sample.steering_wheel_angle.value / e.steering_ratio) <= c.max_ax_steer_rad
                   and abs(angle) <= radians(15.) and raw.t >= self._grade_block_until)
        if not allowed:
            self._pause_ax(dt)
            if self._ax_prior is None:
                return unknown('AX_mild_motion_or_grade_settle_required')
            return self._point(*self._ax_prior, self._ax_source, self._ax_support, raw.t, False,
                self._ax_source is not None, c.ax_std_cap_mps2, 'AX_model_domain_held_finite_lease')
        fresh = self._ax_last_speed is None or raw.ego.v.source_t > self._ax_last_speed
        # An old observation arriving late needs an out-of-sequence filter.
        if fresh and abs(raw.ego.v.source_t - raw.t) > 1e-9:
            self._pause_ax(dt)
            return unknown('speed_aid_not_coincident_with_target')
        updated = False
        if self._ax_x is None:
            if not fresh:
                return unknown('AX_waiting_for_fresh_speed')
            # Broad internal prior is not published as a zero correction.
            bias, variance = self._ax_prior if self._ax_prior is not None else (0., 1.)
            self._ax_x = np.array([raw.ego.v.value, bias, 0., 0.])
            self._ax_p = np.diag([e.speed_sigma_mps ** 2, variance, 0., 0.])
            self._ax_start, self._ax_last_speed = raw.t, raw.ego.v.source_t
            self._ax_count = 1
        else:
            old_ax, old_slope, gravity = self._ax_inputs
            f = np.eye(4)
            f[0, 1], f[0, 2], f[0, 3] = -dt, -dt, dt
            q = np.zeros((4, 4))
            density = c.ax_walk_mps2_sqrt_s ** 2
            q[:2, :2] = density * np.array([[dt ** 3 / 3, -dt ** 2 / 2], [-dt ** 2 / 2, dt]])
            self._ax_x = f @ self._ax_x
            self._ax_x[0] += (old_ax.value - gravity) * dt
            self._ax_p = f @ self._ax_p @ f.T + q
            if fresh:
                h = np.array([1., 0., 0., 0.])
                innovation = raw.ego.v.value - self._ax_x[0]
                self._ax_x, self._ax_p, _ = covariance_update(self._ax_x, self._ax_p,
                    innovation, h, e.speed_sigma_mps ** 2)
                self._ax_last_speed = self._ax_source = raw.ego.v.source_t
                self._ax_count += 1
                self._ax_support = (('speed', raw.ego.v.source_t), ('integrated_ax_last', old_ax.source_t),
                                    ('integrated_grade_last', old_slope.source_t))
                updated = True
        gravity = 9.81 * sin(angle)
        gravity_variance = (9.81 / (100. * (1 + (slope.value / 100.) ** 2) ** 1.5) * e.slope_sigma_pct) ** 2
        old = self._ax_inputs
        for slot, new_source, old_source, variance in (
                (2, raw.ax.source_t, old[0].source_t if old else None, e.ax_sigma_mps2 ** 2),
                (3, slope.source_t, old[1].source_t if old else None, gravity_variance)):
            if old_source is None or new_source > old_source:
                self._ax_x[slot] = 0.
                self._ax_p[slot, :] = self._ax_p[:, slot] = 0.
                self._ax_p[slot, slot] = variance
        self._ax_inputs = (raw.ax, slope, gravity)
        self._ax_p = (self._ax_p + self._ax_p.T) / 2
        ready = (self._ax_count >= c.ax_min_speed_count and raw.t - self._ax_start >= c.ax_min_span_s - 1e-9)
        self._ax_previously_qualified = self._ax_previously_qualified or ready
        return self._point(self._ax_x[1], self._ax_p[1, 1], self._ax_source, self._ax_support,
            raw.t, updated, self._ax_previously_qualified, c.ax_std_cap_mps2, 'speed_innovation_with_augmented_held_input_noise')

    def step(self, sample, *, road_slope, clock_id):
        raw, c, e = sample.raw, self.config, self.evidence
        t = raw.t
        binding = SensorBinding.from_sample(sample, clock_id)
        dt = .01 if self._last is not None else 0.
        protocol_bad = (self._failed or not isfinite(t) or binding != e.binding
            or type(sample.m3_epoch) is not int or sample.m3_epoch < 0
            or self._epoch is not None and sample.m3_epoch < self._epoch
            or self._last is not None and (raw.frame_id.cycle_id != self._last[0] + 1 or abs(t - self._last[1] - .01) > 1e-9))
        self._last = (raw.frame_id.cycle_id, t)
        if self._epoch is not None and sample.m3_epoch != self._epoch:
            self._reset_estimators()
        self._epoch = sample.m3_epoch
        if protocol_bad:
            self._failed = True
            br = ax = unknown('bias_protocol_or_identity_reset_required')
        elif not e.valid_at(binding, t):
            br = ax = unknown('bias_noise_evidence_missing_or_expired')
        else:
            signals = dict(gyro=raw.ego.r, ax=raw.ax, speed=raw.ego.v,
                standstill=raw.ego.standstill, steer=sample.steering_wheel_angle, slope=road_slope)
            signals.update({'wheel_' + str(i): w for i, w in enumerate(raw.ego.wheels or ())})
            bad = {name: self._check(name, s, t) for name, s in signals.items()}
            wheels_ok = (len(raw.ego.wheels or ()) == 4 and not bad['speed']
                         and not any(bad.get('wheel_' + str(i)) for i in range(4)))
            wheel_yaw = 0.
            if wheels_ok:
                fl, fr, rl, rr = (w.value for w in raw.ego.wheels)
                front, rear = (fr - fl) / e.track_m, (rr - rl) / e.track_m
                wheel_yaw = (front + rear) / 2
                wheels_ok = (abs((fl + fr + rl + rr) / 4 - raw.ego.v.value) <= c.speed_agreement_mps
                    and abs(front - rear) <= c.axle_yaw_agreement_radps)
                source = max(w.source_t for w in raw.ego.wheels)
                if wheels_ok and (self._wheel_gate_source is None or source > self._wheel_gate_source):
                    if self._wheel_gate_source is None:
                        self._wheel_gate_yaw = wheel_yaw
                    else:
                        alpha = 1. - np.exp(-(source - self._wheel_gate_source) / c.wheel_yaw_gate_tau_s)
                        self._wheel_gate_yaw += alpha * (wheel_yaw - self._wheel_gate_yaw)
                    self._wheel_gate_source = source
            stopped = (wheels_ok and not bad['standstill'] and raw.ego.standstill.value is True
                       and max(abs(raw.ego.v.value), *(abs(w.value) for w in raw.ego.wheels)) <= c.standstill_speed_mps)
            if stopped and self._still_since is None:
                self._still_since = t
            if not stopped:
                self._still_since = None
            stationary = stopped and t - self._still_since >= c.standstill_dwell_s - 1e-9
            br = self._gyro(sample, bad, wheel_yaw, wheels_ok, stationary, dt)
            ax = self._ax(sample, road_slope, bad, wheel_yaw, wheels_ok, dt)
        def matrix(p):
            return tuple(tuple(float(v) for v in row) for row in p) if p is not None else None
        return OnlineBiasResult(raw.frame_id, sample.m3_epoch, t, clock_id, br, ax,
            unknown('AY_free_bias_bank_roll_not_observable_without_additional_constraint'),
            self._br_count, self._ax_count, matrix(self._br_p), matrix(self._ax_p))
