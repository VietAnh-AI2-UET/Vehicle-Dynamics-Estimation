"""Qualified stationary and in-motion AX-bias estimates for integrated B."""
from collections import deque
from math import atan, radians, sin

from .online_bias_pilot import BiasPoint, OnlineBiasPilot, unknown


class LongitudinalBiasPilot(OnlineBiasPilot):
    """Retain the original measurement gates and the bias random-walk model.

    Over a turn, longitudinal speed also depends on lateral velocity times yaw
    rate. A discrepancy with integrated AX therefore vetoes prediction only.
    Agreement does not identify bias and cannot renew the measurement lease.
    """

    def _reset_estimators(self):
        super()._reset_estimators()
        self._stationary_pairs = deque()
        self._clear_prediction()

    def _clear_prediction(self):
        self._anchor = self._previous_acceleration = None
        self._integral = 0.
        self._velocity_residuals = deque()

    def _stationary_point(self, raw, slope, gravity):
        """A stationary IMU directly observes grade plus bias at coincident sources."""
        c, e, t = self.config, self.evidence, raw.t
        if self._still_since is None or t < self._still_since + c.standstill_dwell_s - 1e-9:
            self._stationary_pairs.clear()
            return None
        pairs = self._stationary_pairs
        # One pair per distinct AX/grade draw. Repeated ECU slope samples cannot
        # average away their shared noise on the faster IMU clock.
        if raw.ax.source_t == slope.source_t and (not pairs or slope.source_t > pairs[-1][0]):
            pairs.append((slope.source_t, raw.ax.value - gravity))
        while pairs and t - pairs[0][0] > 1.:
            pairs.popleft()
        if len(pairs) < 2 or pairs[-1][0] - pairs[0][0] < c.standstill_dwell_s - 1e-9:
            return None
        count = len(pairs)
        start, end = pairs[0][0], pairs[-1][0]
        mean = sum(value for _, value in pairs) / count
        # The derivative of g*sin(atan(slope/100)) is bounded by g/100.
        noise_variance = e.ax_sigma_mps2 ** 2 + (.0981 * e.slope_sigma_pct) ** 2
        scatter = sum((value - mean) ** 2 for _, value in pairs) / (count - 1)
        if scatter > 4 * noise_variance:
            return None
        variance = max(noise_variance, scatter) / count + c.ax_walk_mps2_sqrt_s ** 2 * (t - start)
        if variance > c.ax_std_cap_mps2 ** 2 or t > end + c.source_max_age_s:
            return None
        return BiasPoint(mean, variance, 'tracking' if end == t else 'prediction',
            'AX_stationary_distinct_grade_compensated_pairs', end, min(start, e.information_t),
            min(end + c.source_max_age_s, e.valid_until_t), end == t,
            (('first_ax_grade_pair', start), ('last_ax_grade_pair', end), ('distinct_pairs', count)),
            (e.provenance, 'confirmed_standstill;stationary_mean_not_fused_into_speed_KF'))

    def _consistent_with_speed(self, raw, corrected_acceleration, dt):
        # v - integral(a_x,corr) should change slowly if the held bias remains
        # plausible. Average two adjacent 1 s blocks of distinct speed readings
        # to avoid differentiating individual noisy/held speed samples.
        if self._previous_acceleration is not None:
            self._integral += self._previous_acceleration * dt
        self._previous_acceleration = corrected_acceleration
        history = self._velocity_residuals
        t, v = raw.t, raw.ego.v
        if v.source_t == t and (not history or v.source_t > history[-1][0]):
            history.append((v.source_t, v.value - self._integral))
        while history and history[0][0] < t - 2. - 1e-9:
            history.popleft()
        if not history or history[0][0] > t - 2. + self.config.source_max_age_s:
            return None
        recent = [row for row in history if row[0] > t - 1.]
        early = list(history)[:len(history) - len(recent)]
        if not recent or not early:
            return None
        mean_dt = sum(s for s, _ in recent) / len(recent) - sum(s for s, _ in early) / len(early)
        dv = sum(v for _, v in recent) / len(recent) - sum(v for _, v in early) / len(early)
        return abs(dv) <= self.config.ax_std_cap_mps2 * mean_dt

    def _ax(self, sample, slope, bad, wheel_yaw, wheel_ok, dt):
        raw, e, c = sample.raw, self.evidence, self.config
        point = super()._ax(sample, slope, bad, wheel_yaw, wheel_ok, dt)
        if (not wheel_ok or any(bad.get(key) for key in ('ax', 'speed', 'slope', 'steer'))
                or not e.wheel_applicability or e.wheel_law != 'body_longitudinal_v_plus_minus_track_yaw'
                or not e.grade_independent_of_ax or e.longitudinal_projection != 'grade_only_no_body_pitch'
                or abs(atan(slope.value / 100.)) > radians(15.)):
            self._stationary_pairs.clear()
            self._clear_prediction()
            return point if self._ax_previously_qualified or not point.available else unknown('bias_information_warmup')
        gravity = 9.81 * sin(atan(slope.value / 100.))
        if not self._ax_previously_qualified:
            stationary = self._stationary_point(raw, slope, gravity)
            return stationary or (unknown('bias_information_warmup') if point.available else point)
        if point.updated:
            self._clear_prediction()
            self._anchor = point
        anchor = self._anchor
        if anchor is None:
            return point
        consistent = self._consistent_with_speed(raw, raw.ax.value - gravity - anchor.value, dt)
        if consistent is False:
            self._clear_prediction()
        if point.available or point.reason != 'bias_prediction_lease_expired' or consistent is not True:
            return point
        # Beyond the original lease, only bridge a measured turn. A settling
        # grade, wheel rejection or any missing input is insufficient evidence.
        turning = (abs(self._wheel_gate_yaw) > c.max_ax_yaw_radps
                   or abs(sample.steering_wheel_angle.value / e.steering_ratio) > c.max_ax_steer_rad)
        if not turning or raw.t < self._grade_block_until:
            return point
        age = raw.t - anchor.source_t
        variance = anchor.variance + c.ax_walk_mps2_sqrt_s ** 2 * age
        if variance > c.ax_std_cap_mps2 ** 2:
            return unknown('AX_turn_prediction_uncertainty_limit')
        # Current-frame lease: the next publication requires a fresh veto check.
        return BiasPoint(anchor.value, variance, 'prediction', 'AX_turn_prediction_speed_consistency_checked',
            anchor.source_t, anchor.information_t, raw.t, False, anchor.support,
            anchor.evidence + ('random_walk_from_last_speed_update;speed_consistency_veto_only',))
