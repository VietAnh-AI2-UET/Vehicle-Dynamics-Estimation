"""Bounded prediction across brief rejected wheel observations.

The frozen AY observer and accepted gyro/AX algorithms remain unchanged.
No wheel/AY measurement is assimilated during a coast. State/covariance use
the same process and held-control noise model; source counts do not advance.
Invalid identity/evidence, large disagreement or an exhausted budget reset
through the original observer. No files, reference input, simulator or M6.
"""
from dataclasses import dataclass, replace
from math import isfinite

import numpy as np

from .ay_bias_pilot import AyBiasPilot, AyBiasResult, bicycle_model, model_step
from .backend_contract import validate_parameter_read
from .integrated_state_b import IntegratedSession, IntegratedStateBackend
from .lateral_calibration import SensorBinding
from .online_bias_pilot import BiasPoint, unknown
from .simulation_estimates import unavailable


@dataclass(frozen=True)
class ContinuityConfig:
    max_prediction_s: float = .06
    max_axle_disagreement_radps: float = .24

    def __post_init__(self):
        if (not isfinite(self.max_prediction_s) or not 0 < self.max_prediction_s <= .1
                or not isfinite(self.max_axle_disagreement_radps)
                or not .12 < self.max_axle_disagreement_radps <= .24):
            raise ValueError('bounded short wheel prediction configuration required')


@dataclass(frozen=True)
class ContinuityResult(AyBiasResult):
    continuity: str = 'normal'
    anchor_t: float | None = None
    wheel_information_t: float | None = None
    monitor_reason: str = ''
    model_stop_reason: str | None = None


class ContinuousAyPilot(AyBiasPilot):
    def __init__(self, settings, evidence, *, continuity=ContinuityConfig()):
        self.continuity_config = continuity
        super().__init__(settings, evidence)

    def _clear_filter(self):
        super()._clear_filter()
        self._trusted = None

    def _eligible(self, sample, clock_id, parameters):
        """Preflight only; the original step remains authoritative on hard failures."""
        raw, e, t = sample.raw, self.evidence, sample.raw.t
        if (self._failed or self.x is None or self._trusted is None
                or self._last is None or sample.m3_epoch != self._epoch
                or raw.frame_id.cycle_id != self._last[0] + 1
                or abs(t - self._last[1] - .01) > 1e-9 or raw.ego.t != t
                or not self._trusted.ay_bias.available):
            return False
        binding = SensorBinding.from_sample(sample, clock_id)
        if not e.valid_at(binding, t, self.settings.nominal):
            return False
        try:
            validate_parameter_read(parameters, sample, clock_id, 'M6.nominal_only', self.settings.nominal)
        except ValueError:
            return False
        p = self.settings.nominal
        if parameters.version != 0 or parameters.ratios != (p.cf_n_per_rad / p.mass_kg, p.cr_n_per_rad / p.mass_kg):
            return False
        wheels = raw.ego.wheels or ()
        if len(wheels) != 4:
            return False
        signals = dict(ay=raw.ay, speed=raw.ego.v, steer=sample.steering_wheel_angle)
        signals.update({'wheel_' + str(i): w for i, w in enumerate(wheels)})
        for name, s in signals.items():
            if (s is None or s.valid is not True or s.value is None or not isfinite(s.value)
                    or s.source_t is None or not isfinite(s.source_t)
                    or not 0 <= t - s.source_t <= self.config.source_max_age_s + 1e-9):
                return False
            previous = self._sources.get(name)
            if previous and (s.source_t < previous[0] or s.source_t == previous[0] and s.value != previous[1]):
                return False
        observed_ay = self._sources.get('ay')
        if (raw.ay.source_t > self._ay_source and abs(raw.ay.source_t - t) > 1e-9
                and (observed_ay is None or raw.ay.source_t > observed_ay[0])):
            return False
        values = [w.value for w in wheels]
        speed = raw.ego.v.value
        axle = abs((values[1] - values[0] - values[3] + values[2]) / e.sensors.track_m)
        until = min(self._trusted.t + self.continuity_config.max_prediction_s,
                    self._wheel_source + self.continuity_config.max_prediction_s,
                    self._trusted.ay_bias.valid_until_t)
        return (speed >= self.config.min_speed_mps and abs(sum(values) / 4 - speed) <= .15
            and .12 < axle <= self.continuity_config.max_axle_disagreement_radps
            and t <= until)

    def step(self, sample, *, road_slope, clock_id, parameters):
        if not self._eligible(sample, clock_id, parameters):
            original = super().step(sample, road_slope=road_slope, clock_id=clock_id, parameters=parameters)
            if original.ay_bias.available:
                self._trusted = original
            return ContinuityResult(**vars(original), wheel_information_t=self._wheel_source)
        raw, t, c, e = sample.raw, sample.raw.t, self.config, self.evidence
        accepted = self.accepted.step(sample, road_slope=road_slope, clock_id=clock_id)
        anchor = self._trusted
        self._last = raw.frame_id.cycle_id, t
        reason = 'brief_wheel_rejection_bounded_prediction'
        point = unknown(reason)
        try:
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                self.x, f = model_step(self.x, self._inputs[0].value, self._inputs[1].value, .01, self.settings.nominal)
                q = np.zeros(10)
                q[:4] = np.array([c.vy_walk_mps_sqrt_s, c.yaw_walk_radps_sqrt_s,
                                 c.gravity_walk_mps2_sqrt_s, c.bias_walk_mps2_sqrt_s]) ** 2 * .01
                self.p = f @ self.p @ f.T + np.diag(q)
                for slot, new, old, variance in (
                        (8, raw.ego.v, self._inputs[0], e.sensors.speed_sigma_mps ** 2),
                        (9, sample.steering_wheel_angle, self._inputs[1], e.steering_sigma_handwheel_rad ** 2)):
                    if new.source_t > old.source_t:
                        self.x[slot] = 0.
                        self.p[slot, :] = self.p[:, slot] = 0.
                        self.p[slot, slot] = variance
                self._inputs = raw.ego.v, sample.steering_wheel_angle
                self.p = (self.p + self.p.T) / 2
                _, _, predicted, h, envelope = bicycle_model(self.x, raw.ego.v.value,
                    sample.steering_wheel_angle.value, self.settings.nominal)
                af, ar, specific = envelope
                if max(abs(af), abs(ar)) > c.max_slip_rad or abs(specific) > c.max_specific_ay_mps2:
                    raise ValueError('short prediction outside nominal tire envelope')
                ay_nis = (raw.ay.value - predicted[0]) ** 2 / (h[0] @ self.p @ h[0] + e.ay_sigma_mps2 ** 2)
                if ay_nis > 100.:
                    raise ValueError('AY outlier cannot be hidden by wheel prediction')
                if (not np.isfinite(self.x).all() or not np.isfinite(self.p).all()
                        or np.linalg.eigvalsh(self.p).min() < -1e-9
                        or abs(self.x[3]) > c.max_abs_bias_mps2 or abs(self.x[2]) > c.max_gravity_mps2):
                    raise ValueError('short prediction outside posterior domain')
                until = min(anchor.ay_bias.valid_until_t,
                    anchor.t + self.continuity_config.max_prediction_s,
                    self._wheel_source + self.continuity_config.max_prediction_s)
                if self.p[3, 3] <= c.max_bias_std_mps2 ** 2:
                    point = BiasPoint(float(self.x[3]), float(self.p[3, 3]), 'prediction', reason,
                        anchor.ay_bias.source_t, anchor.ay_bias.information_t, until, False,
                        anchor.ay_bias.support + (('prediction_speed', raw.ego.v.source_t),
                            ('prediction_steer', sample.steering_wheel_angle.source_t)),
                        anchor.ay_bias.evidence + ('rejected_wheel_and_AY_not_assimilated;finite_coast_budget',))
                else:
                    reason = 'brief_wheel_prediction_uncertainty_limit'
                    point = unknown(reason)
                # Validation ledger may advance; accepted measurement information does not.
                signals = dict(ay=raw.ay, speed=raw.ego.v, steer=sample.steering_wheel_angle)
                signals.update({'wheel_' + str(i): w for i, w in enumerate(raw.ego.wheels)})
                self._sources.update({name: (s.source_t, s.value) for name, s in signals.items()})
        except (ValueError, FloatingPointError, np.linalg.LinAlgError):
            self._clear_filter()
            reason = 'brief_wheel_prediction_failed'
            point = unknown(reason)
        return ContinuityResult(raw.frame_id, sample.m3_epoch, t, clock_id, accepted, point, reason, (),
            anchor.information_rank, anchor.information_ratio,
            tuple(map(float, self.x)) if self.x is not None else None,
            tuple(tuple(map(float, row)) for row in self.p) if self.p is not None else None,
            continuity='coasting', anchor_t=anchor.t, wheel_information_t=self._wheel_source)


class ContinuousStateBackend(IntegratedStateBackend):
    def __init__(self, settings, model_evidence, slope_noise):
        super().__init__(settings, model_evidence, slope_noise)
        self.pilot = ContinuousAyPilot(settings, model_evidence)
        # Same-input diagnostic only. Its agreement is NOT independent evidence.
        self.monitor = AyBiasPilot(settings, model_evidence)
        self._model_stop = self._monitor_epoch = None

    def step(self, sample, **kwargs):
        if sample.m3_epoch != self._monitor_epoch:
            self._model_stop = None
            self._monitor_epoch = sample.m3_epoch
        monitored = self.monitor.step(sample, road_slope=kwargs['road_slope'],
            clock_id=kwargs['clock_id'], parameters=kwargs['parameters'])
        if monitored.reason in ('AY_bias_or_bank_model_domain', 'AY_model_innovation_inconsistent'):
            self._model_stop = monitored.reason
        out = super().step(sample, **kwargs)
        out = replace(out, bias_producer=replace(out.bias_producer,
            monitor_reason=monitored.reason, model_stop_reason=self._model_stop))
        if self._model_stop:
            reason = 'nominal_model_contradiction_requires_new_epoch:' + self._model_stop
            bad = unavailable(sample.raw.t, reason)
            out = replace(out, vy=bad, beta=bad, yaw=bad, bank=bad, gravity=bad, ay_bias=bad,
                ay_corr=bad, correction_covariance=None,
                native=replace(out.native, valid=False, reason=reason),
                bias_producer=replace(out.bias_producer, continuity='model_stop'))
            return out
        if out.bias_producer.continuity == 'coasting':
            out = replace(out, native=replace(out.native, valid=False, reason=out.bias_producer.reason))
        return out


class ContinuousSession(IntegratedSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        old = self.backend
        backend = ContinuousStateBackend(old.settings, old.evidence, old.slope_noise)
        self.backend = backend
