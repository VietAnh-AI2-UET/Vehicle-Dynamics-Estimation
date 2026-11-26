"""Research-only gyro and gyro/wheel observers with a joint bias state."""
from dataclasses import dataclass, replace
from math import isfinite, radians

import numpy as np

from .ay_bias_pilot import AyBiasPilot, AyBiasResult, bicycle_model, model_step, structural_information
from .backend_contract import validate_parameter_read
from .integrated_state_b import IntegratedSession, IntegratedStateBackend
from .lateral_calibration import SensorBinding
from .online_bias_pilot import BiasPoint, OnlineBiasPilot, unknown


class StandstillBiasPilot(OnlineBiasPilot):
    """Reuse the existing zero-yaw qualification and filter; never calibrate from wheel yaw."""

    def _gyro(self, sample, bad, wheel_yaw, wheel_ok, stationary, dt):
        if stationary:
            return super()._gyro(sample, bad, wheel_yaw, wheel_ok, stationary, dt)
        return unknown('standstill_calibration_only')


@dataclass(frozen=True)
class YawSourceResult(AyBiasResult):
    measurement_support: tuple = ()
    joint_state: tuple | None = None
    joint_covariance: tuple | None = None
    nis: float | None = None
    nis_dof: int = 0


class YawSourcePilot(AyBiasPilot):
    """Same lateral process as A, with one appended state b_r in rad/s.

    B holds the calibrated bias mean and treats its error as a static nuisance.
    C learns the gyro bias jointly. The ten-state projection is a marginal for
    the existing output adapter; the estimator retains the full posterior.
    """

    calibration_lease_s = 60.0
    calibration_std_floor = radians(.02)

    def __init__(self, settings, evidence, *, mode):
        if mode not in ('B', 'C'):
            raise ValueError('expected experimental mode B or C')
        self.mode = mode
        self._calibration = None
        super().__init__(settings, evidence)
        self.accepted = StandstillBiasPilot(evidence.sensors)

    def _clear_filter(self):
        super()._clear_filter()
        self._gyro_source = None
        self._gyro_count = 0

    def _initialize(self, t, seed):
        e = self.evidence
        sigma = e.parameter_relative_sigma
        track = e.sensors.track_m
        bias = seed.value if seed else 0.0
        bias_variance = max(self.calibration_std_floor ** 2, seed.variance) if seed else radians(2) ** 2
        self.x = np.array([0., 0., 0., 0., 1., 1., 1., 0., 0., 0., bias])
        self.p = np.diag([1., radians(20.) ** 2, 1., .5 ** 2, 4 * sigma ** 2,
                          4 * sigma ** 2, 4 * sigma ** 2,
                          4 * (e.sensors.track_sigma_m / track) ** 2, 0., 0., bias_variance])
        self._start = t

    def _predict(self):
        c = self.config
        self.x[:10], f_lateral = model_step(self.x[:10], self._inputs[0].value,
                                           self._inputs[1].value, .01, self.settings.nominal)
        f = np.eye(11)
        f[:10, :10] = f_lateral
        walks = np.zeros(11)
        walks[:4] = c.vy_walk_mps_sqrt_s, c.yaw_walk_radps_sqrt_s, c.gravity_walk_mps2_sqrt_s, c.bias_walk_mps2_sqrt_s
        if self.mode == 'C':
            walks[10] = self.accepted.config.gyro_walk_radps_sqrt_s
        self.p = f @ self.p @ f.T + np.diag(walks ** 2 * .01)

    def _reset_control_noise(self, v, steer):
        e = self.evidence
        variances = (e.sensors.speed_sigma_mps ** 2, e.steering_sigma_handwheel_rad ** 2)
        for offset, (signal, variance) in enumerate(zip((v, steer), variances)):
            if self._inputs is None or signal.source_t > self._inputs[offset].source_t:
                slot = 8 + offset
                self.x[slot] = 0.
                self.p[slot, :] = self.p[:, slot] = 0.
                self.p[slot, slot] = variance
        self._inputs = v, steer

    def _measurements(self, sample, wheel_yaw, expected, h):
        raw, e = sample.raw, self.evidence
        measurements = []

        def add(name, source, actual, prediction, row, variance):
            if abs(source - raw.t) > 1e-9:
                raise ValueError('new measurement arrived out of sequence')
            measurements.append((name, source, actual - prediction, row, variance))

        if self._ay_source is None or raw.ay.source_t > self._ay_source:
            add('ay', raw.ay.source_t, raw.ay.value, expected[0], np.r_[h[0], 0.], e.ay_sigma_mps2 ** 2)
        wheel_t = max(w.source_t for w in raw.ego.wheels)
        if (self.mode == 'C' and (self._wheel_source is None or wheel_t > self._wheel_source)
                and all(w.source_t == raw.t for w in raw.ego.wheels)):
            add('wheel_yaw', wheel_t, wheel_yaw, expected[1], np.r_[h[1], 0.],
                (e.sensors.wheel_sigma_mps / e.sensors.track_m) ** 2)
        gyro = raw.ego.r
        if self._gyro_source is None or gyro.source_t > self._gyro_source:
            row = np.zeros(11)
            row[1] = row[10] = 1.
            add('gyro_raw', gyro.source_t, gyro.value, self.x[1] + self.x[10], row,
                e.sensors.gyro_sigma_radps ** 2)
        return measurements

    def step(self, sample, *, road_slope, clock_id, parameters):
        accepted = self.accepted.step(sample, road_slope=road_slope, clock_id=clock_id)
        raw, c, e, nominal = sample.raw, self.config, self.evidence, self.settings.nominal
        t, rank, ratio = raw.t, 0, 0.
        used, support, nis, dof = (), (), None, 0
        gyro_point = unknown('joint_gyro_bias_unavailable')

        def result(reason, point=None, *, clear=False):
            if clear:
                self._clear_filter()
            joint = tuple(map(float, self.x)) if self.x is not None else None
            covariance = tuple(tuple(map(float, row)) for row in self.p) if self.p is not None else None
            bias_outputs = replace(accepted, yaw_bias=gyro_point,
                                   gyro_updates=self._gyro_count, gyro_covariance=None)
            return YawSourceResult(raw.frame_id, sample.m3_epoch, t, clock_id, bias_outputs,
                point if point is not None else unknown(reason), reason, used, rank, ratio,
                joint[:10] if joint else None,
                tuple(row[:10] for row in covariance[:10]) if covariance else None,
                measurement_support=support, joint_state=joint, joint_covariance=covariance,
                nis=nis, nis_dof=dof)

        binding = SensorBinding.from_sample(sample, clock_id)
        bad_protocol = (self._failed or binding != e.sensors.binding or not isfinite(t) or raw.ego.t != t
            or self._last is not None and (raw.frame_id.cycle_id != self._last[0] + 1 or abs(t - self._last[1] - .01) > 1e-9)
            or self._epoch is not None and sample.m3_epoch < self._epoch)
        self._last = (raw.frame_id.cycle_id, t)
        if self._epoch is not None and sample.m3_epoch != self._epoch:
            self._clear_filter()
            self._sources.clear()
            self._calibration = None
        self._epoch = sample.m3_epoch
        if bad_protocol:
            self._failed = True
            self._calibration = None
            return result('AY_protocol_or_identity_reset_required', clear=True)
        try:
            validate_parameter_read(parameters, sample, clock_id, 'M6.nominal_only', nominal)
        except ValueError:
            return result('AY_nominal_authority_or_parameter_contract_invalid', clear=True)
        if (parameters.version != 0 or parameters.ratios != (nominal.cf_n_per_rad / nominal.mass_kg,
                nominal.cr_n_per_rad / nominal.mass_kg) or not e.valid_at(binding, t, nominal)):
            return result('AY_model_noise_projection_evidence_missing_or_expired', clear=True)
        signals = dict(ay=raw.ay, speed=raw.ego.v, steer=sample.steering_wheel_angle, gyro=raw.ego.r)
        signals.update({'wheel_' + str(i): w for i, w in enumerate(raw.ego.wheels or ())})
        errors = [self._input_error(name, signal, t) for name, signal in signals.items()]
        error = next((v for v in errors if v), None)
        if error or len(raw.ego.wheels or ()) != 4:
            return result(error or 'AY_four_wheel_sources_required', clear=True)
        if accepted.yaw_bias.available and accepted.yaw_bias.updated:
            self._calibration = accepted.yaw_bias
        seed = self._calibration
        calibration_until = min(e.valid_until_t, e.sensors.valid_until_t,
                                seed.source_t + self.calibration_lease_s) if seed else None
        if seed and t > calibration_until:
            seed = None
        if seed and self.mode == 'B':
            gyro_point = replace(seed, variance=max(seed.variance, self.calibration_std_floor ** 2),
                 quality='tracking' if seed.updated and seed.source_t == t else 'prediction',
                 updated=seed.updated and seed.source_t == t, valid_until_t=calibration_until,
                 reason='standstill_only_gyro_bias_calibration',
                 evidence=(e.sensors.provenance, 'zero_yaw_standstill;static_bias;finite_calibration_lease'))
        fl, fr, rl, rr = (w.value for w in raw.ego.wheels)
        track = e.sensors.track_m
        wheel_yaw = ((fr - fl) + (rr - rl)) / (2 * track)
        if (raw.ego.v.value < c.min_speed_mps or abs((fl + fr + rl + rr) / 4 - raw.ego.v.value) > .15
                or abs((fr - fl - rr + rl) / track) > .12):
            return result('AY_low_speed_or_wheel_model_domain', clear=True)
        if self.mode == 'B' and seed is None:
            return result('gyro_standstill_calibration_missing_or_expired', clear=True)
        rank, ratio = structural_information(raw.ego.v.value, nominal)
        if rank < 4 or ratio < c.structural_ratio_min:
            return result('AY_bicycle_information_rank_or_condition', clear=True)

        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                if self.x is None:
                    self._initialize(t, seed)
                else:
                    self._predict()
                self._reset_control_noise(raw.ego.v, sample.steering_wheel_angle)
                _, _, predicted, h, (af, ar, specific) = bicycle_model(self.x[:10], raw.ego.v.value,
                    sample.steering_wheel_angle.value, nominal)
                if max(abs(af), abs(ar)) > c.max_slip_rad or abs(specific) > c.max_specific_ay_mps2:
                    return result('AY_nominal_linear_tire_envelope', clear=True)
                measurements = self._measurements(sample, wheel_yaw, predicted, h)
                if measurements:
                    names, times, residuals, jacobians, variances = zip(*measurements)
                    hs, measurement_noise = np.array(jacobians), np.diag(variances)
                    innovation = np.array(residuals)
                    s = hs @ self.p @ hs.T + measurement_noise
                    dof = len(names)
                    nis = float(innovation @ np.linalg.solve(s, innovation))
                    if nis / dof > 100.:
                        return result('AY_measurement_outlier')
                    self._nis.append((t, nis / dof))
                    while self._nis and t - self._nis[0][0] > c.model_window_s:
                        self._nis.popleft()
                    if (len(self._nis) >= 20 and t - self._nis[0][0] >= .8
                            and np.mean([v for _, v in self._nis]) > c.model_nis_mean_limit):
                        return result('AY_model_innovation_inconsistent', clear=True)
                    gain = np.linalg.solve(s, hs @ self.p).T
                    gain[4:8, :] = 0.
                    if self.mode == 'B':
                        gain[10, :] = 0.
                    j = np.eye(11) - gain @ hs
                    self.x += gain @ innovation
                    self.p = j @ self.p @ j.T + gain @ measurement_noise @ gain.T
                    self.p = (self.p + self.p.T) / 2
                    used, support = names, tuple(zip(names, times))
                    for name, source in support:
                        if name == 'ay':
                            self._ay_source = source
                            self._ay_count += 1
                        elif name == 'gyro_raw':
                            self._gyro_source = source
                            self._gyro_count += 1
                        else:
                            self._wheel_source = source
                            self._wheel_count += 1
                    last_sources = [('ay', self._ay_source), ('gyro_raw', self._gyro_source)]
                    if self.mode == 'C':
                        last_sources.append(('wheel_yaw', self._wheel_source))
                    if all(source is not None for _, source in last_sources):
                        self._last_information = max(source for _, source in last_sources)
                        self._last_support = tuple(last_sources) + (('speed', raw.ego.v.source_t),
                                                                     ('steer', sample.steering_wheel_angle.source_t))
                if abs(self.x[3]) > c.max_abs_bias_mps2 or abs(self.x[2]) > c.max_gravity_mps2:
                    return result('AY_bias_or_bank_model_domain', clear=True)
                ready = (t - self._start >= c.min_span_s and self._ay_count >= c.min_ay_sources
                         and self._gyro_count >= c.min_wheel_sources and self._last_information is not None
                         and (self.mode == 'B' or self._wheel_count >= c.min_wheel_sources))
                if not ready:
                    return result('AY_distinct_source_information_warmup')
                until = min(e.valid_until_t, e.sensors.valid_until_t,
                            self._last_information + c.max_prediction_s)
                if self.mode == 'B':
                    until = min(until, calibration_until)
                if t > until:
                    return result('AY_information_expired')
                information_t = min(e.information_t, e.sensors.information_t)
                evidence = (e.provenance, e.sensors.provenance, 'yaw_source_' + self.mode,
                            'joint_covariance;raw_measurements;not_for_M6_learning')
                output_support = self._last_support
                if seed and self.mode == 'B':
                    output_support += (('bias_calibration_gyro', seed.source_t),)
                    evidence += ('standstill_calibration_applied_to_gyro_model',)
                if self.mode == 'C' and self.p[10, 10] <= self.accepted.config.gyro_std_cap_radps ** 2:
                    gyro_point = BiasPoint(float(self.x[10]), float(self.p[10, 10]), 'tracking' if used else
                        'prediction', 'joint_raw_gyro_wheel_bias', self._last_information,
                        information_t, until, bool(used), self._last_support, evidence)
                if self.p[3, 3] > c.max_bias_std_mps2 ** 2:
                    return result('AY_bias_uncertainty_limit')
                reason = 'AY_nominal_bicycle_bias_tracking'
                point = BiasPoint(float(self.x[3]), float(self.p[3, 3]), 'tracking' if used else 'prediction',
                    reason, self._last_information, information_t, until, bool(used), output_support, evidence)
                return result(reason, point)
        except (FloatingPointError, np.linalg.LinAlgError, ValueError):
            return result('AY_numerical_or_source_model_failure', clear=True)


class YawSourceBackend(IntegratedStateBackend):
    def step(self, sample, **kwargs):
        out = super().step(sample, **kwargs)
        producer = out.bias_producer
        native = replace(out.native, state=producer.joint_state, covariance=producer.joint_covariance,
                         state_names=out.native.state_names + ('b_r',))
        return replace(out, native=native, bias_consumption=tuple(
            (key, ('gyro_raw_in_joint_M3;static_standstill_bias' if self.pilot.mode == 'B' else
                   'gyro_raw_in_joint_M3;gyro_bias_jointly_estimated') if key == 'b_r' else value)
            for key, value in out.bias_consumption))


class YawSourceSession(IntegratedSession):
    def __init__(self, *args, mode, **kwargs):
        super().__init__(*args, **kwargs)
        old = self.backend
        self.backend = YawSourceBackend(old.settings, old.evidence, old.slope_noise)
        self.backend.pilot = YawSourcePilot(old.settings, old.evidence, mode=mode)
