"""Single M3 posterior with causal gyro/wheel measurement availability."""
from dataclasses import dataclass, replace

import numpy as np

from vde.ay_bias_pilot import bicycle_model, structural_information
from vde.backend_contract import validate_parameter_read
from vde.integrated_state_b import IntegratedSession
from vde.lateral_calibration import SensorBinding
from vde.m3_yaw_source_pilot import YawSourceBackend, YawSourcePilot, YawSourceResult
from vde.online_bias_pilot import BiasPoint, unknown
from .reanchor import ReanchorSession


@dataclass(frozen=True)
class UnifiedResult(YawSourceResult):
    gyro_permitted: bool = False
    wheel_domain: bool = False
    gyro_weight: float = 0.
    wheel_weight: float = 1.
    anchor_reason: str = ''
    anchor_source_t: float | None = None
    anchor_expiry: float | None = None
    prior_reset: bool = False
    yaw_age: float | None = None


class UnifiedYawPilot(YawSourcePilot):
    max_yaw_prediction_s = .06
    weight_step = .01 / .30
    min_wheel_weight = .15

    def __init__(self, settings, evidence):
        super().__init__(settings, evidence, mode='B')
        self.anchor = ReanchorSession(evidence.sensors, settings.initializer, qualify_wheel_zero=True)
        self._motion_source_t = None
        self._post_motion_stop = False

    def _clear_filter(self):
        super()._clear_filter()
        self._bias_source_t = None
        self._gyro_weight, self._wheel_weight = 0., 1.

    def _predict(self):
        super()._predict()
        self.p[10, 10] += .01 * ReanchorSession.hold_walk_variance

    def _anchor_for_motion(self, anchor, speed, speed_healthy):
        if speed_healthy and speed.value >= self.config.min_speed_mps:
            self._motion_source_t = speed.source_t
        if anchor.anchor is None:
            self._post_motion_stop = False
        if anchor.anchor_updated:
            self._post_motion_stop = (self._motion_source_t is not None
                                      and self._motion_source_t < anchor.anchor.first_t)
        return self._post_motion_stop and anchor.wheel_zero is not None and anchor.guarded_bias.available

    def _bind_bias(self, bias):
        # New priors come from a separate standstill episode. Marginalizing the
        # old nuisance retains the lateral covariance and all its past effects.
        if self._bias_source_t != bias.source_t:
            self.x[10] = bias.value
            self.p[10, :] = self.p[:, 10] = 0.
            self.p[10, 10] = bias.variance
            self._bias_source_t = bias.source_t

    def _measure(self, sample, gyro_allowed, wheel, ay_healthy):
        raw, e = sample.raw, self.evidence
        t = raw.t
        _, _, predicted, h, (af, ar, specific) = bicycle_model(self.x[:10], raw.ego.v.value,
            sample.steering_wheel_angle.value, self.settings.nominal)
        if max(abs(af), abs(ar)) > self.config.max_slip_rad or abs(specific) > self.config.max_specific_ay_mps2:
            return None
        rows = []
        if ay_healthy and raw.ay.source_t == t and (self._ay_source is None or t > self._ay_source):
            rows.append(('ay', raw.ay.value - predicted[0], np.r_[h[0], 0.], e.ay_sigma_mps2 ** 2))
        if (wheel is not None and all(w.source_t == t for w in raw.ego.wheels)
                and (self._wheel_source is None or t > self._wheel_source)):
            variance = (e.sensors.wheel_sigma_mps / e.sensors.track_m) ** 2 / self._wheel_weight
            rows.append(('wheel_yaw', wheel - predicted[1], np.r_[h[1], 0.], variance))
        if gyro_allowed and raw.ego.r.source_t == t and (self._gyro_source is None or t > self._gyro_source):
            row = np.zeros(11)
            row[1] = row[10] = 1.
            variance = e.sensors.gyro_sigma_radps ** 2 / self._gyro_weight
            rows.append(('gyro_raw', raw.ego.r.value - self.x[1] - self.x[10], row, variance))
        return rows

    def _update(self, rows, t):
        names, residuals, jacobians, variances = zip(*rows)
        h, v, innovation = np.array(jacobians), np.diag(variances), np.array(residuals)
        s = h @ self.p @ h.T + v
        nis = float(innovation @ np.linalg.solve(s, innovation)) / len(rows)
        if nis > 100.:
            return (), 'AY_measurement_outlier', nis
        self._nis.append((t, nis))
        c = self.config
        while self._nis and t - self._nis[0][0] > c.model_window_s:
            self._nis.popleft()
        if (len(self._nis) >= 20 and t - self._nis[0][0] >= .8
                and np.mean([v for _, v in self._nis]) > c.model_nis_mean_limit):
            return (), 'AY_model_innovation_inconsistent', nis
        k = np.linalg.solve(s, h @ self.p).T
        k[4:8, :] = k[10, :] = 0.
        j = np.eye(11) - k @ h
        self.x += k @ innovation
        p = j @ self.p @ j.T + k @ v @ k.T
        self.p = (p + p.T) / 2
        if 'ay' in names:
            self._ay_source, self._ay_count = t, self._ay_count + 1
        if 'wheel_yaw' in names:
            self._wheel_source, self._wheel_count = t, self._wheel_count + 1
        if 'gyro_raw' in names:
            self._gyro_source, self._gyro_count = t, self._gyro_count + 1
        return names, None, nis

    def step(self, sample, *, road_slope, clock_id, parameters):
        raw, e, c = sample.raw, self.evidence, self.config
        t, nominal = raw.t, self.settings.nominal
        accepted = self.accepted.step(sample, road_slope=road_slope, clock_id=clock_id)
        anchor = self.anchor.step(sample, clock_id=clock_id)
        br = anchor.guarded_bias
        certificate = anchor.anchor
        br_point = (BiasPoint(br.value, br.variance, 'tracking' if anchor.anchor_updated else 'prediction',
            br.reason, br.source_t, br.information_t, br.valid_until_t, anchor.anchor_updated,
            (('standstill_gyro', br.source_t), ('standstill_flag', certificate.standstill_t)), br.evidence)
            if br.available else unknown(br.reason))
        used, nis, dof, rank, ratio = (), None, 0, 0, 0.
        gyro_allowed = wheel_ok = reset = False
        age = None

        def result(reason, point=None, *, clear=False):
            cleared = clear and self.x is not None
            if clear:
                self._clear_filter()
            x = tuple(map(float, self.x)) if self.x is not None else None
            p = tuple(tuple(map(float, r)) for r in self.p) if self.p is not None else None
            aux = replace(accepted, yaw_bias=br_point, gyro_updates=self._gyro_count, gyro_covariance=None)
            return UnifiedResult(frame_id=raw.frame_id, m3_epoch=sample.m3_epoch, t=t, clock_id=clock_id,
                accepted_biases=aux, ay_bias=point or unknown(reason), reason=reason, source_updates=used,
                information_rank=rank, information_ratio=ratio, state=x[:10] if x else None,
                covariance=tuple(row[:10] for row in p[:10]) if p else None,
                measurement_support=tuple((name, t) for name in used), joint_state=x, joint_covariance=p,
                nis=nis, nis_dof=dof, gyro_permitted=gyro_allowed, wheel_domain=wheel_ok,
                gyro_weight=self._gyro_weight, wheel_weight=self._wheel_weight, anchor_reason=br.reason,
                anchor_source_t=br.source_t, anchor_expiry=br.valid_until_t, prior_reset=reset or cleared, yaw_age=age)

        binding = SensorBinding.from_sample(sample, clock_id)
        if (self._failed or binding != e.sensors.binding or raw.ego.t != t or
                self._last is not None and (raw.frame_id.cycle_id != self._last[0]+1 or abs(t-self._last[1]-.01) > 1e-9) or
                self._epoch is not None and sample.m3_epoch < self._epoch):
            self._failed = True
            br_point = unknown('unified_input_identity_invalid')
            return result('AY_protocol_or_identity_reset_required', clear=True)
        self._last = (raw.frame_id.cycle_id, t)
        if self._epoch is not None and sample.m3_epoch != self._epoch:
            self._clear_filter()
            self._sources.clear()
            self._motion_source_t = None
            self._post_motion_stop = False
        self._epoch = sample.m3_epoch
        try:
            validate_parameter_read(parameters, sample, clock_id, 'M6.nominal_only', nominal)
        except ValueError:
            return result('AY_nominal_authority_or_parameter_contract_invalid', clear=True)
        if (parameters.version != 0 or parameters.ratios != (nominal.cf_n_per_rad/nominal.mass_kg,
                nominal.cr_n_per_rad/nominal.mass_kg) or not e.valid_at(binding, t, nominal)):
            return result('AY_model_noise_projection_evidence_missing_or_expired', clear=True)

        v, steer, gyro = raw.ego.v, sample.steering_wheel_angle, raw.ego.r
        bad_speed = self._input_error('speed', v, t)
        bad_steer = self._input_error('steer', steer, t)
        permitted = self._anchor_for_motion(anchor, v, bad_speed is None)
        if bad_speed or bad_steer or v.value < c.min_speed_mps:
            return result(bad_speed or bad_steer or 'AY_low_speed_model_domain', clear=True)

        ay_healthy = self._input_error('ay', raw.ay, t) is None
        gyro_healthy = self._input_error('gyro', gyro, t) is None
        gyro_allowed = bool(permitted and gyro_healthy and gyro.source_t > br.source_t)
        wheels = raw.ego.wheels or ()
        wheel_errors = [self._input_error(f'wheel_{i}', w, t) for i, w in enumerate(wheels)]
        wheel = None
        if len(wheels) == 4 and not any(wheel_errors) and len({w.source_t for w in wheels}) == 1:
            fl, fr, rl, rr = (w.value for w in wheels)
            track = e.sensors.track_m
            wheel_ok = abs((fl+fr+rl+rr)/4-v.value) <= .15 and abs((fr-fl-rr+rl)/track) <= .12
            if wheel_ok:
                wheel = ((fr-fl)+(rr-rl))/(2*track)
        rank, ratio = structural_information(v.value, nominal)
        if rank < 4 or ratio < c.structural_ratio_min:
            return result('AY_bicycle_information_rank_or_condition', clear=True)
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                if self.x is None:
                    if not ay_healthy or (not wheel_ok and not gyro_allowed):
                        return result('unified_moving_source_unavailable')
                    self._initialize(t, None)
                    reset = True
                else:
                    self._predict()
                if gyro_allowed:
                    self._bind_bias(br)
                    self._gyro_weight = min(1., self._gyro_weight + self.weight_step)
                    self._wheel_weight = max(self.min_wheel_weight, self._wheel_weight - self.weight_step)
                else:
                    self._gyro_weight = 0.
                    self._wheel_weight = min(1., self._wheel_weight + self.weight_step)
                self._reset_control_noise(v, steer)
                observations = self._measure(sample, gyro_allowed, wheel, ay_healthy)
                if observations is None:
                    return result('AY_nominal_linear_tire_envelope', clear=True)
                if observations:
                    dof = len(observations)
                    used, rejection, nis = self._update(observations, t)
                    if rejection:
                        # Keep a bounded prediction on a single rejected draw.
                        if rejection != 'AY_measurement_outlier':
                            return result(rejection, clear=True)
                if not (abs(self.x[3]) <= c.max_abs_bias_mps2 and abs(self.x[2]) <= c.max_gravity_mps2):
                    return result('AY_bias_or_bank_model_domain', clear=True)
                yaw_sources = tuple((name, stamp) for name,stamp in
                    (('wheel_yaw', self._wheel_source), ('gyro_raw', self._gyro_source)) if stamp is not None)
                yaw_t = max((stamp for _,stamp in yaw_sources), default=None)
                if yaw_t is None or self._ay_source is None:
                    return result('AY_distinct_source_information_warmup', clear=t-self._start > self.max_yaw_prediction_s)
                age = max(t-yaw_t, t-self._ay_source)
                if age > self.max_yaw_prediction_s + 1e-9:
                    return result('unified_yaw_or_ay_support_expired', clear=True)
                if (t-self._start < c.min_span_s or self._ay_count < c.min_ay_sources or
                        self._wheel_count + self._gyro_count < c.min_wheel_sources):
                    return result('AY_distinct_source_information_warmup')
                if self.p[3,3] > c.max_bias_std_mps2 ** 2:
                    return result('AY_bias_uncertainty_limit')
                source_t = max(yaw_t, self._ay_source)
                expiry = min(e.valid_until_t, e.sensors.valid_until_t, min(yaw_t,self._ay_source)+self.max_yaw_prediction_s)
                if t > expiry:
                    return result('unified_yaw_or_ay_support_expired', clear=True)
                support = (('ay', self._ay_source), *yaw_sources, ('speed', v.source_t), ('steer', steer.source_t))
                if self._bias_source_t is not None:
                    support += (('used_standstill_gyro_prior', self._bias_source_t),)
                updating = bool(used) and age <= c.source_max_age_s + 1e-9
                reason = 'unified_joint_tracking' if age <= c.source_max_age_s + 1e-9 else 'unified_bounded_prediction'
                point = BiasPoint(float(self.x[3]), float(self.p[3,3]), 'tracking' if updating else 'prediction',
                    reason, source_t, min(e.information_t, e.sensors.information_t), expiry, updating, support,
                    (e.provenance, e.sensors.provenance, 'single_posterior;shared_gyro_calibration_error;no_M6'))
                return result(reason, point)
        except (FloatingPointError, np.linalg.LinAlgError, ValueError):
            return result('AY_numerical_or_source_model_failure', clear=True)


class UnifiedYawBackend(YawSourceBackend):
    def step(self, sample, **kwargs):
        out = super().step(sample, **kwargs)
        producer = out.bias_producer
        native = out.native
        if producer.reason == 'unified_bounded_prediction' and out.yaw.available:
            native = replace(native, valid=False, reason='unified_bounded_prediction')
        consumption = tuple((axis, 'gyro_raw_once_with_shared_anchored_nuisance' if axis == 'b_r' else rule)
                            for axis,rule in out.bias_consumption)
        return replace(out, native=native, bias_consumption=consumption)


class UnifiedYawSession(IntegratedSession):
    def __init__(self, *args, track_m=None, **kwargs):
        super().__init__(*args, **kwargs)
        b = self.backend
        e = b.evidence
        if track_m is not None:
            sensors = replace(e.sensors, track_m=track_m, provenance=e.sensors.provenance + ';track_stress')
            e = replace(e, sensors=sensors)
        self.backend = UnifiedYawBackend(b.settings, e, b.slope_noise)
        self.backend.pilot = UnifiedYawPilot(b.settings, e)
