"""Verified short-gap reacquisition of the existing single M3 posterior."""
from dataclasses import dataclass, field, replace

import numpy as np

from vde.online_bias_pilot import unknown
from .unified import UnifiedResult, UnifiedYawBackend, UnifiedYawPilot, UnifiedYawSession


PUBLIC_AGE = UnifiedYawPilot.max_yaw_prediction_s
INTERNAL_AGE = .35
FRESH_AGE = .03
RESIDUAL_LIMIT = 9.
EPS = 1e-9


@dataclass
class Verification:
    source: str
    previous_yaw_t: float
    anchor_t: float | None
    deadline_t: float
    samples: dict = field(default_factory=lambda: {'ay': [], 'yaw': []})

    def observe(self, accepted, t):
        if 'ay' in accepted:
            self.samples['ay'].append(t)
        if self.source in accepted:
            self.samples['yaw'].append(t)

    def ready(self):
        return all(len(s) >= 4 and s[-1] - s[0] >= span - EPS
                   for s, span in ((self.samples['ay'], .04), (self.samples['yaw'], .06)))


@dataclass(frozen=True)
class ReacquisitionResult(UnifiedResult):
    recovery: str = 'normal'
    required_yaw: str | None = None
    old_yaw_t: float | None = None
    reacquire_until_t: float | None = None
    verified_ay: tuple = ()
    verified_yaw: tuple = ()
    verification_nis: float | None = None


class ReacquisitionPilot(UnifiedYawPilot):
    def __init__(self, settings, evidence):
        super().__init__(settings, evidence)
        self.pending = None
        self.last_qualified_t = None
        self._verification_failed = False
        self._verification_nis = None

    def _measure(self, sample, gyro_allowed, wheel, ay_healthy):
        rows = super()._measure(sample, gyro_allowed, wheel, ay_healthy)
        if rows is not None and self.pending is not None:
            return [row for row in rows if row[0] in ('ay', self.pending.source)]
        return rows

    def _update(self, rows, t):
        if self.pending is not None and (self.pending.samples['yaw'] or
                                         any(row[0] == self.pending.source for row in rows)):
            # The guard uses declared nominal sensor noise, before the
            # measurement weights used by the actual EKF update.
            sensors = self.evidence.sensors
            nominal = {'ay': self.evidence.ay_sigma_mps2**2, 'gyro_raw': sensors.gyro_sigma_radps**2,
                       'wheel_yaw': (sensors.wheel_sigma_mps / sensors.track_m)**2}
            names, errors, derivatives, _ = zip(*rows)
            h, y = np.asarray(derivatives), np.asarray(errors)
            covariance = h @ self.p @ h.T + np.diag([nominal[name] for name in names])
            each = y**2/np.diag(covariance)
            joint = float(y @ np.linalg.solve(covariance, y))/len(rows)
            self._verification_nis = max(float(each.max()), joint)
            if self._verification_nis > RESIDUAL_LIMIT:
                self._verification_failed = True
                return (), 'AY_measurement_outlier', self._verification_nis
        return super()._update(rows, t)

    def _decorate(self, output, state, proof=None):
        return ReacquisitionResult(**vars(output), recovery=state,
            required_yaw=None if proof is None else proof.source,
            old_yaw_t=None if proof is None else proof.previous_yaw_t,
            reacquire_until_t=None if proof is None else proof.deadline_t,
            verified_ay=() if proof is None else tuple(proof.samples['ay']),
            verified_yaw=() if proof is None else tuple(proof.samples['yaw']),
            verification_nis=self._verification_nis)

    def _hidden(self, output, reason):
        return replace(output, ay_bias=unknown(reason), reason=reason,
                       state=None, covariance=None, joint_state=None, joint_covariance=None)

    def _return_to_standard(self):
        self.pending = None
        self.last_qualified_t = None
        self._clear_filter()

    def _public_lease(self, output):
        if not output.ay_bias.available:
            return output
        latest_yaw = max(t for name, t in output.ay_bias.support if name in ('gyro_raw', 'wheel_yaw'))
        expiry = min(output.ay_bias.valid_until_t, min(latest_yaw, self._ay_source) + PUBLIC_AGE)
        if output.t > expiry:
            return self._hidden(output, 'short_gap_waiting_for_fresh_yaw')
        return replace(output, ay_bias=replace(output.ay_bias, valid_until_t=expiry))

    def _publication_quality(self, output):
        if not output.ay_bias.available or output.yaw_age > FRESH_AGE + EPS:
            return False
        covariance = np.asarray(output.covariance)
        vy_cap, yaw_cap = self.settings.ekf.variance_caps[:2]
        return (np.isfinite(covariance).all() and np.isfinite(output.state).all()
                and covariance[0, 0] <= vy_cap and covariance[1, 1] <= yaw_cap
                and covariance[2, 2] <= .15**2 and abs(output.state[2]) < 9.81
                and np.linalg.eigvalsh(covariance).min() >= -EPS)

    def step(self, sample, **kwargs):
        now = sample.raw.t
        self._verification_failed = False
        self._verification_nis = None
        timed_out = self.pending
        if self._epoch is not None and sample.m3_epoch != self._epoch:
            self._return_to_standard()
            timed_out = None
        if timed_out is not None and now > timed_out.deadline_t + EPS:
            self._return_to_standard()
        else:
            timed_out = None
        prior_ok = (self.x is not None and self.last_qualified_t is not None
            and now-self.last_qualified_t <= .09 + EPS and self._ay_source is not None
            and now-self._ay_source <= FRESH_AGE + EPS)
        holder = self.pending if self.pending is not None else None
        self.max_yaw_prediction_s = INTERNAL_AGE if holder is not None or prior_ok else PUBLIC_AGE
        try:
            output = super().step(sample, **kwargs)
        finally:
            self.max_yaw_prediction_s = PUBLIC_AGE
        if timed_out is not None:
            return self._decorate(self._hidden(output, 'short_gap_deadline_expired'), 'deadline_expired', timed_out)

        if output.prior_reset and holder is None:
            self.last_qualified_t = None
        if holder is None and prior_ok and self.x is not None and output.yaw_age is not None and output.yaw_age > PUBLIC_AGE + EPS:
            sources = [(t, key) for key,t in (('gyro_raw',self._gyro_source), ('wheel_yaw',self._wheel_source)) if t is not None]
            if sources:
                yaw_t, source = max(sources, key=lambda p:p[0])
                anchor = self._bias_source_t if source == 'gyro_raw' else None
                if (now-yaw_t > PUBLIC_AGE + EPS and now-self._ay_source <= FRESH_AGE + EPS and
                        (source == 'wheel_yaw' or anchor is not None and anchor == output.anchor_source_t)):
                    holder = self.pending = Verification(source,yaw_t,anchor,yaw_t+INTERNAL_AGE)
                    return self._decorate(self._hidden(output,'short_gap_waiting_for_fresh_yaw'), 'waiting',holder)
            self._return_to_standard()
            return self._decorate(self._hidden(output,'short_gap_unqualified_yaw_history'),'unqualified_history')
        if holder is None:
            return self._decorate(self._public_lease(output), 'normal')

        anchor_replaced = (holder.source == 'gyro_raw' and
                           (output.anchor_source_t != holder.anchor_t or output.anchor_expiry is None or now > output.anchor_expiry))
        accepted_proof = {'yaw' if name == holder.source else name for name in output.source_updates}
        proof_stale = any(stamps and now-stamps[-1] > FRESH_AGE + EPS and key not in accepted_proof
                          for key, stamps in holder.samples.items())
        ay_expired = self._ay_source is not None and now-self._ay_source > PUBLIC_AGE + EPS
        failures = ((self._verification_failed, 'innovation_rejected'),
                    (anchor_replaced, 'anchor_changed'), (ay_expired, 'verification_ay_expired'),
                    (proof_stale, 'verification_source_stale'),
                    (self.x is None or output.prior_reset, 'model_or_input_invalid'))
        detail = next((reason for failed, reason in failures if failed), None)
        if detail is not None:
            self._return_to_standard()
            reason = 'short_gap_' + detail
            return self._decorate(self._hidden(output,reason),detail,holder)
        if holder.samples['yaw'] or 'yaw' in accepted_proof:
            holder.observe(output.source_updates, now)
        if holder.ready() and self._publication_quality(output):
            self.pending = None
            point = replace(output.ay_bias, evidence=output.ay_bias.evidence +
                ('short_gap_reacquired_from_distinct_innovations',))
            return self._decorate(self._public_lease(replace(output,ay_bias=point)), 'verified',holder)
        return self._decorate(self._hidden(output,'short_gap_verification_pending'),'waiting',holder)


class ReacquisitionBackend(UnifiedYawBackend):
    def step(self, sample, **kwargs):
        result = super().step(sample, **kwargs)
        if result.native.valid and result.yaw.available:
            self.pilot.last_qualified_t = result.t
        return result


class ReacquisitionSession(UnifiedYawSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        old = self.backend
        self.backend = ReacquisitionBackend(old.settings,old.evidence,old.slope_noise)
        self.backend.pilot = ReacquisitionPilot(old.settings,old.evidence)
