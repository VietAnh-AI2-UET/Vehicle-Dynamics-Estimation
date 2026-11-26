"""Confirm an ECU grade step with causal longitudinal velocity balance."""

from collections import deque
from dataclasses import dataclass, replace
from math import atan, isfinite, radians, sin, sqrt
from statistics import mean, median

from vde.bias_removal import _finite_number
from vde.lateral_calibration import SensorBinding
from vde.online_bias_pilot import unknown
from vde.simulation_estimates import unavailable

from .grade_ax_transition import (BIAS_LEASE_S, CLUSTER_RAD, EPS, G, SETTLE_S,
    GradeEvidence, GradeTransition, SourcePair, TransitionBias, TransitionGrade)
from .reacquisition import ReacquisitionBackend, ReacquisitionSession


SPAN, ENDPOINTS = 15, 6
WINDOW = SPAN + ENDPOINTS
MAX_ANCHOR_AGE_S = .12
RETURN_RAD = radians(.45)


@dataclass(frozen=True)
class VelocityProof:
    sources: tuple
    bias_source_t: float
    bias_valid_until_t: float
    old_rate_error_mps2: float
    new_rate_error_mps2: float
    limit_mps2: float
    accepted: bool


def velocity_proof(pairs, anchor, old_grade, evidence):
    def error(predicted_gravity):
        corrected = [p.ax_mps2-anchor.value-g for p,g in zip(pairs, predicted_gravity)]
        increments = [(v+w)*.5*(q.t-p.t) for v,w,p,q in
                      zip(corrected, corrected[1:], pairs, pairs[1:])]
        return mean((pairs[i+SPAN].speed_mps - pairs[i].speed_mps - sum(increments[i:i+SPAN]))
                    /(pairs[i+SPAN].t-pairs[i].t) for i in range(ENDPOINTS))

    new = error([G*sin(p.grade_rad) for p in pairs])
    old = error([G*sin(old_grade)]*len(pairs))
    span = min(pairs[i+SPAN].t - pairs[i].t for i in range(ENDPOINTS))
    # Integrals overlap. Use the count in one integral, without treating the
    # six overlapping integrals as independent acceleration measurements.
    rate_var = (2*evidence.speed_sigma_mps**2/ENDPOINTS/span**2
                +(evidence.ax_sigma_mps2**2+(G/100.*evidence.slope_sigma_pct)**2)/SPAN
                + anchor.variance)
    limit = min(.20, .08+1.5*sqrt(rate_var))
    accepted = abs(new) <= limit and abs(old)-abs(new) >= .06
    return VelocityProof(tuple(p.t for p in pairs), anchor.source_t,
        min(anchor.valid_until_t, anchor.source_t+BIAS_LEASE_S), old, new, limit, accepted)


def aligned_pair(sample, slope, last):
    ax, speed, t = sample.raw.ax, sample.raw.ego.v, sample.raw.t
    if any(s is None or s.valid is not True or not _finite_number(s.value) or not _finite_number(s.source_t)
           or not 0. <= t-s.source_t <= .03+EPS for s in (slope, ax, speed)):
        return None
    stamp = slope.source_t
    if ((last is not None and stamp <= last+EPS)
            or any(abs(s.source_t-stamp) > EPS for s in (ax, speed))):
        return None
    return SourcePair(stamp, atan(slope.value/100.), ax.value, speed.value)


class VelocityGuard:
    def __init__(self):
        self.proposer = GradeTransition()
        self.phase = 'steady'
        self.event = self.proof = None
        self.release = False
        self.last_source = None
        self.settle_until = None
        self._window = deque(maxlen=WINDOW)
        self._returned = deque(maxlen=4)
        self._proposed = False
        self._anchor = None
        self._old_grade = None
        self.reason = 'steady'

    def _reset_transition(self):
        self.phase, self.reason = 'steady', 'steady'
        self._window.clear()
        self._returned.clear()
        self._proposed = False
        self._anchor = self._old_grade = self.settle_until = None

    def _reject(self, reason):
        self.phase, self.reason = 'conflict', reason
        self._returned.clear()

    def update(self, sample, slope, anchor, evidence, eligible):
        self.event = self.proof = None
        self.release = False
        t = sample.raw.t
        pair = aligned_pair(sample, slope, self.last_source)
        if pair is not None:
            self.last_source = pair.t

        if self.phase == 'settling':
            if t < self.settle_until-EPS:
                return
            self._reset_transition()
            self.release = True

        if self.phase == 'conflict':
            if pair is not None:
                gap = pair.t-self._returned[-1].t if self._returned else .02
                if gap > .021+EPS or abs(pair.grade_rad-self._old_grade) > RETURN_RAD:
                    self._returned.clear()
                if abs(pair.grade_rad-self._old_grade) <= RETURN_RAD:
                    self._returned.append(pair)
                if len(self._returned) == 4:
                    self.proposer = GradeTransition()
                    self.proposer.quiet.extend(self._returned)
                    self.proposer.last = pair.t
                    self._reset_transition()
                    self.reason, self.release = 'returned_to_old_grade', True
            return

        # Read the old hypothesis before the predecessor updates its center.
        quiet = self.proposer.quiet
        old_grade = median(p.grade_rad for p in quiet) if len(quiet) >= 7 else None
        self.proposer.update(sample, slope)
        if self.phase == 'steady':
            if (pair is None or not eligible or old_grade is None
                    or self.proposer.phase == 'steady'):
                return
            if (anchor is None or not anchor.available or not anchor.updated or
                    not 0. < pair.t-anchor.source_t <= MAX_ANCHOR_AGE_S+EPS or t > anchor.valid_until_t):
                self._old_grade = old_grade
                self._reject('velocity_balance_requires_recent_bias_anchor')
                return
            self.phase, self.reason = 'pending', 'building_velocity_window'
            self._anchor, self._old_grade = anchor, old_grade
        if not eligible:
            self._reject('motion_domain_changed_during_confirmation')
            return
        expiry = min(self._anchor.valid_until_t, self._anchor.source_t+BIAS_LEASE_S)
        if t > expiry+EPS:
            self._reject('velocity_window_bias_anchor_expired')
            return
        self._proposed = self._proposed or self.proposer.event is not None
        if not self._proposed and self.proposer.phase == 'steady':
            self._reset_transition()
            return
        if pair is None:
            return
        if self._window and abs(pair.t-self._window[-1].t-.02) > EPS:
            self._reject('velocity_window_source_gap')
            return
        self._window.append(pair)
        if len(self._window) != WINDOW or not self._proposed:
            return
        recent = list(self._window)[-4:]
        angles = [p.grade_rad for p in recent]
        if max(angles)-min(angles) > CLUSTER_RAD:
            return
        self.proof = velocity_proof(list(self._window), self._anchor, self._old_grade, evidence)
        if not self.proof.accepted:
            self._reject('velocity_balance_disagrees_or_is_ambiguous')
            return
        self.event = GradeEvidence(tuple(p.t for p in recent), mean(angles), self.proof.new_rate_error_mps2)
        self.phase, self.reason, self.settle_until = 'settling', 'velocity_balance_confirmed', t+SETTLE_S


class ClosureGrade(TransitionGrade):
    def update(self, signal, *, binding, t, noise):
        if self.monitor.phase == 'pending':
            self.clear()
            return unavailable(t, 'road_slope_waits_for_velocity_balance')
        point = super().update(signal, binding=binding, t=t, noise=noise)
        if self.monitor.event is not None and point.available:
            point = replace(point, reason='ECU_slope_step_confirmed_by_velocity_balance',
                            evidence=point.evidence + ('longitudinal_velocity_balance_at_aligned_sources',))
        return point


class ClosureBias(TransitionBias):
    def _reset_estimators(self):
        super()._reset_estimators()
        self._awaiting_new_speed_update = False

    def _ax(self, sample, slope, bad, wheel_yaw, wheel_ok, dt):
        self._awaiting_new_speed_update |= self.monitor.release
        point = super()._ax(sample, slope, bad, wheel_yaw, wheel_ok, dt)
        if point.updated:
            self._awaiting_new_speed_update = False
        if self._awaiting_new_speed_update and point.available:
            return unknown('bax_requires_first_post_transition_speed_update')
        return point


class VelocityClosureBackend(ReacquisitionBackend):
    def __init__(self, existing):
        super().__init__(existing.settings, existing.evidence, existing.slope_noise)
        self.pilot = existing.pilot
        self.monitor_identity = None
        self.monitor = VelocityGuard()
        self.grade = ClosureGrade(self.monitor)
        self.pilot.accepted = ClosureBias(existing.evidence.sensors, self.monitor)

    def step(self, sample, *, road_slope, clock_id, parameters):
        identity = SensorBinding.from_sample(sample, clock_id), sample.m3_epoch
        if identity != self.monitor_identity:
            self.monitor = self.grade.monitor = self.pilot.accepted.monitor = VelocityGuard()
            self.monitor_identity = identity
        e = self.evidence.sensors
        ax = self.pilot.accepted
        t, steer = sample.raw.t, sample.steering_wheel_angle
        speed, wheels = sample.raw.ego.v, sample.raw.ego.wheels or ()
        wheel_agreement = (len(wheels) == 4 and all(s.valid is True and _finite_number(s.value)
                and _finite_number(s.source_t) and 0 <= t-s.source_t <= ax.config.source_max_age_s+EPS
                for s in (speed, *wheels))
            and abs(mean(w.value for w in wheels)-speed.value) <= ax.config.speed_agreement_mps
            and abs(wheels[1].value-wheels[0].value-wheels[3].value+wheels[2].value)/e.track_m
                <= ax.config.axle_yaw_agreement_radps)
        eligible = (steer.valid is True and _finite_number(steer.value) and _finite_number(steer.source_t)
            and 0 <= t-steer.source_t <= ax.config.source_max_age_s+EPS
            and abs(steer.value/e.steering_ratio) <= ax.config.max_ax_steer_rad
            and ax._wheel_gate_yaw is not None and isfinite(ax._wheel_gate_yaw)
            and abs(ax._wheel_gate_yaw) <= ax.config.max_ax_yaw_radps and wheel_agreement)
        if (e.valid_at(identity[0], t) and e.grade_independent_of_ax and e.wheel_applicability
                and e.longitudinal_projection == 'grade_only_no_body_pitch'):
            self.monitor.update(sample, road_slope, ax.tracking_point, e, eligible)
        out = super().step(sample, road_slope=road_slope, clock_id=clock_id, parameters=parameters)
        if self.monitor.phase != 'steady':
            out = replace(out, ax_corr=unavailable(t, 'ax_correction_waits_for_confirmed_grade_and_bias'))
        return out


class VelocityClosureSession(ReacquisitionSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.backend = VelocityClosureBackend(self.backend)
