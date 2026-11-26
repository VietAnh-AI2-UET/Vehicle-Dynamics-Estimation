"""Repeat robust zero-yaw calibration, with optional disagreement suspension."""
from collections import deque
from dataclasses import dataclass, replace
from math import isfinite, radians, sqrt
from statistics import median

from vde.bias_removal import BiasReason, WheelProfile, _signal_reason, YawBiasInitializer
from vde.lateral_calibration import SensorBinding
from vde.simulation_estimates import SimulationChannel, unavailable


@dataclass(frozen=True)
class StandstillAnchor:
    value: float
    variance: float
    source_t: float
    first_t: float
    standstill_t: float
    valid_until_t: float
    inliers: int


@dataclass(frozen=True)
class WheelZero:
    value: float
    variance: float
    first_t: float
    source_t: float
    count: int


@dataclass(frozen=True)
class ReanchorFrame:
    frame_id: object
    epoch: int
    clock_id: str
    coordinate_contract: str
    t: float
    held_bias: SimulationChannel
    guarded_bias: SimulationChannel
    corrected_yaw: SimulationChannel
    anchor: StandstillAnchor | None
    anchor_updated: bool
    suspended_since: float | None
    mismatch_source_t: float | None
    wheel_zero: WheelZero | None = None


class ReanchorSession:
    variance_floor = radians(.025) ** 2
    hold_walk_variance = radians(.015) ** 2
    lease_s = 20.
    max_source_age_s = .03
    disagreement_window_s = 1.5
    min_pairs = 60
    max_pair_gap_s = .065
    scale_error_bound = .125

    def __init__(self, sensors, initializer, *, qualify_wheel_zero=False):
        self.sensors = sensors
        self.qualify_wheel_zero = qualify_wheel_zero
        gate = replace(initializer.gate, wheel_profile=WheelProfile.REQUIRED_ALL,
                       vehicle_enter_mps=.12, vehicle_exit_mps=.17, wheel_enter_mps=.12, wheel_exit_mps=.17,
                       entry_dwell_s=.25, yaw_max_age_s=.03, speed_max_age_s=.03, standstill_max_age_s=.03)
        config = replace(initializer, gate=gate, window_samples=41, min_samples=41, min_span_s=.40,
                         min_inliers=32, min_inlier_span_s=.32, min_half_inliers=10,
                         max_robust_scale_radps=2 * sensors.gyro_sigma_radps,
                         max_half_shift_radps=max(radians(.05), sensors.gyro_sigma_radps))
        self.collector = YawBiasInitializer(config)
        self.anchor = None
        self._sequence = None
        self._motion_pairs = deque()
        self._wheel_at_stop = deque(maxlen=100)
        self.wheel_zero = None
        self.suspended_since = self.mismatch_source_t = None

    def _wheel_rate(self, wheels):
        fl, fr, rl, rr = (w.value for w in wheels)
        return ((fr - fl) + (rr - rl)) / (2 * self.sensors.track_m)

    def _collect_wheel_zero(self, ego, steering_ok):
        t, wheels = ego.t, ego.wheels or ()
        recent = (len(wheels) == 4 and steering_ok and
            _signal_reason('standstill', ego.standstill, t, self.max_source_age_s) is None and
            ego.standstill.value is True and
            all(_signal_reason('speed', s, t, self.max_source_age_s) is None and abs(s.value) <= .12
                for s in (ego.v, *wheels)))
        if not recent:
            self._wheel_at_stop.clear()
        elif all(w.source_t == t for w in wheels):
            self._wheel_at_stop.append((t, self._wheel_rate(wheels)))

    def _fit_wheel_zero(self):
        samples = self._wheel_at_stop
        if len(samples) < 50 or samples[-1][0] - samples[0][0] < .97:
            return None
        center = median(v for _, v in samples)
        sigma = self.sensors.wheel_sigma_mps / self.sensors.track_m
        inliers = [(t, v) for t, v in samples if abs(v - center) <= 3.5 * sigma]
        if len(inliers) < .8 * len(samples):
            return None
        n = len(inliers)
        mean = sum(v for _, v in inliers) / n
        sampled = sum((v - mean)**2 for _, v in inliers) / (n - 1)
        variance = max(sigma**2, sampled) / n + radians(.04)**2
        if abs(mean) <= 2.5 * sqrt(variance):
            return None
        return WheelZero(mean, variance, inliers[0][0], inliers[-1][0], n)

    def _disagrees(self, ego):
        t = ego.t
        if (not self.sensors.wheel_applicability or
                self.sensors.wheel_law != 'body_longitudinal_v_plus_minus_track_yaw'):
            return False
        if self._motion_pairs and t - self._motion_pairs[-1][0] > self.max_pair_gap_s:
            self._motion_pairs.clear()
        wheels = ego.wheels or ()
        if (len(wheels) != 4 or any(_signal_reason(name, s, t, self.max_source_age_s) is not None
                for name, s in (('r', ego.r), ('v', ego.v), *((f'w{i}', w) for i, w in enumerate(wheels))))
                or ego.v.value < 3.):
            return False
        if any(w.source_t != t for w in wheels) or ego.r.source_t != t or ego.v.source_t != t:
            return False
        fl, fr, rl, rr = (w.value for w in wheels)
        track = self.sensors.track_m
        if abs((fl + fr + rl + rr) / 4 - ego.v.value) > .15 or abs((fr - fl - rr + rl) / track) > .12:
            self._motion_pairs.clear()
            return False
        yaw = self._wheel_rate(wheels)
        if self.wheel_zero is not None:
            yaw -= self.wheel_zero.value
        self._motion_pairs.append((t, ego.r.value - self.anchor.value - yaw, yaw))
        while t - self._motion_pairs[0][0] > self.disagreement_window_s + 1e-9:
            self._motion_pairs.popleft()
        n = len(self._motion_pairs)
        if n < self.min_pairs:
            return False
        mean_difference = sum(p[1] for p in self._motion_pairs) / n
        mean_yaw = sum(p[2] for p in self._motion_pairs) / n
        variance = self.anchor.variance + self.hold_walk_variance * (t - self.anchor.source_t)
        if self.wheel_zero is not None:
            variance += self.wheel_zero.variance
        variance += (self.sensors.gyro_sigma_radps ** 2 +
                     ((1 + self.scale_error_bound) * self.sensors.wheel_sigma_mps / track) ** 2) / n
        threshold = 2.5 * sqrt(variance) + self.scale_error_bound * abs(mean_yaw)
        return abs(mean_difference) > threshold

    def step(self, sample, *, clock_id):
        raw, e = sample.raw, self.sensors
        ego, t = raw.ego, raw.t
        identity = raw.frame_id, sample.m3_epoch, clock_id, raw.coordinate_contract, t
        empty = unavailable(t, 'standstill_anchor_unavailable')
        if not e.valid_at(SensorBinding.from_sample(sample, clock_id), t) or ego.t != t:
            self.collector.reset('binding_or_evidence_invalid')
            self.anchor = self.suspended_since = self.mismatch_source_t = self._sequence = None
            self._motion_pairs.clear()
            self._wheel_at_stop.clear()
            self.wheel_zero = None
            return ReanchorFrame(*identity, empty, empty, empty, None, False, None, None)
        if self._sequence is not None:
            epoch, cycle, last_t = self._sequence
            if t <= last_t or raw.frame_id.cycle_id <= cycle or sample.m3_epoch < epoch:
                empty = unavailable(t, 'nonadvancing_frame_or_epoch')
                return ReanchorFrame(*identity, empty, empty, empty, None, False, None, None)
            if (sample.m3_epoch != epoch or raw.frame_id.cycle_id != cycle + 1 or abs(t - last_t - .01) > 1e-9):
                self.collector.reset('epoch_or_source_gap')
                self.anchor = self.suspended_since = self.mismatch_source_t = None
                self._motion_pairs.clear()
                self._wheel_at_stop.clear()
                self.wheel_zero = None
        self._sequence = sample.m3_epoch, raw.frame_id.cycle_id, t

        steering = sample.steering_wheel_angle
        updated = False
        steering_ok = (_signal_reason('steer', steering, t, self.max_source_age_s) is None and
                       abs(steering.value) <= radians(6.))
        if self.qualify_wheel_zero:
            self._collect_wheel_zero(ego, steering_ok)
        if not steering_ok:
            self.collector.reset('steering_not_qualified_for_zero_yaw')
        else:
            result = self.collector.update(ego)
            if result.reason is BiasReason.ACCEPTED:
                d, source = result.diagnostics, ego.r.source_t
                variance = max(self.variance_floor, (max(e.gyro_sigma_radps, d.robust_scale_radps)) ** 2 / d.inliers)
                self.anchor = StandstillAnchor(result.bias_r, variance, source, source - d.span_s,
                    ego.standstill.source_t, min(e.valid_until_t, source + self.lease_s), d.inliers)
                self.wheel_zero = self._fit_wheel_zero() if self.qualify_wheel_zero else None
                self.collector.reset('next_nonoverlapping_zero_yaw_window')
                self._motion_pairs.clear()
                self.suspended_since = self.mismatch_source_t = None
                updated = True

        a = self.anchor
        if a is None or t > a.valid_until_t:
            self._motion_pairs.clear()
            if a is not None:
                empty = unavailable(t, 'standstill_anchor_expired')
            return ReanchorFrame(*identity, empty, empty, empty, a, False,
                                 self.suspended_since, self.mismatch_source_t)

        if self.suspended_since is None and not updated and self._disagrees(ego):
            self.suspended_since = t
            self.mismatch_source_t = ego.r.source_t
        variance = a.variance + self.hold_walk_variance * (t - a.source_t)
        evidence = (e.provenance, 'zero_yaw_standstill_with_vehicle_wheels_steering',
                    'conditional_held_anchor_not_independent_m3_aiding')
        held = SimulationChannel(a.value, 'online_tracking' if updated else 'online_prediction',
            'standstill_bias_reanchored' if updated else 'standstill_bias_held',
            t, a.source_t, a.first_t, a.valid_until_t, variance, evidence)
        gated = unavailable(t, 'gyro_wheel_disagreement_cause_unresolved') if self.suspended_since is not None else held
        yaw = unavailable(t, 'corrected_yaw_missing_active_bias_or_gyro')
        if gated.available and _signal_reason('r', ego.r, t, self.max_source_age_s) is None:
            g = ego.r
            expiry = min(a.valid_until_t, g.source_t + self.max_source_age_s)
            if expiry >= t and g.source_t >= a.source_t and isfinite(g.value):
                yaw = SimulationChannel(g.value - a.value, 'model_estimate',
                    'raw_gyro_minus_standstill_bias_monitor', t, g.source_t, a.first_t, expiry,
                    2 * (e.gyro_sigma_radps ** 2 + variance), evidence + ('shared_covariance_upper_bound',))
        return ReanchorFrame(*identity, held, gated, yaw, a, updated, self.suspended_since,
                             self.mismatch_source_t, self.wheel_zero)
