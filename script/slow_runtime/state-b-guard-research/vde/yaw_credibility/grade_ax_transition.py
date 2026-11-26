"""Research-only slope step confirmation and bounded longitudinal bias carry."""

from collections import deque
from dataclasses import dataclass, replace
from math import atan, radians, sin
from statistics import mean, median

from vde.bias_removal import _finite_number
from vde.lateral_calibration import SensorBinding
from vde.m3_yaw_source_pilot import StandstillBiasPilot
from vde.online_bias_pilot import unknown
from vde.simulation_estimates import GradeLowPass, SimulationConfig, unavailable

from .reacquisition import ReacquisitionBackend, ReacquisitionSession


G, EPS = 9.81, 1e-9
STEP_RAD = radians(.9)
CLUSTER_RAD = radians(1.)
MAX_SPEED_SPREAD = .19
MAX_AX_DISCREPANCY = .20
SETTLE_S = .20
BIAS_LEASE_S = .55
GRADE_STD_FLOOR_RAD = radians(.15)


@dataclass(frozen=True)
class SourcePair:
    t: float
    grade_rad: float
    ax_mps2: float
    speed_mps: float


@dataclass(frozen=True)
class GradeEvidence:
    sources: tuple
    mean_rad: float
    ax_discrepancy_mps2: float


class GradeTransition:
    def __init__(self):
        self.quiet = deque(maxlen=15)
        self.shifted = deque(maxlen=4)
        self.last = None
        self.phase = 'steady'
        self.settle_until = None
        self.event = None
        self.release = False
        self.direction = None

    def _abort(self):
        self.phase, self.direction = 'steady', None
        self.settle_until = None
        self.shifted.clear()

    def update(self, sample, slope):
        self.event, self.release = None, False
        raw, t = sample.raw, sample.raw.t
        if self.phase == 'settling' and t >= self.settle_until - EPS:
            self._abort()
            self.release = True

        if any(s is None or s.valid is not True or not _finite_number(s.value) or not _finite_number(s.source_t)
               or not -EPS <= t-s.source_t <= .03+EPS for s in (raw.ax, raw.ego.v, slope)):
            return
        stamp = slope.source_t
        if (self.last is not None and stamp <= self.last + EPS
                or any(abs(stamp-s.source_t) > EPS for s in (raw.ax, raw.ego.v))):
            return
        if self.last is not None and stamp-self.last > .04+EPS:
            self._abort()
            self.quiet.clear()
            self.release = False
        self.last = stamp
        angle = atan(slope.value/100.)
        if abs(angle) > radians(15.):
            return
        pair = SourcePair(stamp, angle, raw.ax.value, raw.ego.v.value)
        if len(self.quiet) < 7:
            self.quiet.append(pair)
            return

        center = median(p.grade_rad for p in self.quiet)
        offset = angle - center
        if abs(offset) < STEP_RAD:
            if self.phase in ('pending', 'conflict'):
                self._abort()
            self.quiet.append(pair)
            return
        side = 1 if offset > 0. else -1
        if self.phase == 'settling':
            self.settle_until = None
        if side != self.direction:
            self.shifted.clear()
        self.direction = side
        if self.phase != 'conflict':
            self.phase = 'pending'
        self.release = False
        self.shifted.append(pair)
        if len(self.shifted) < 4 or any(b.t-a.t > .021+EPS for a,b in zip(self.shifted, list(self.shifted)[1:])):
            return
        angles = [p.grade_rad for p in self.shifted]
        if max(angles)-min(angles) > CLUSTER_RAD:
            return
        discrepancy = (median(p.ax_mps2 for p in self.shifted) - median(p.ax_mps2 for p in self.quiet)
                       - G*(sin(median(angles)) - sin(center)))
        if any(max(p.speed_mps for p in window)-min(p.speed_mps for p in window) > MAX_SPEED_SPREAD
               for window in (self.quiet, self.shifted)) or abs(discrepancy) > MAX_AX_DISCREPANCY:
            self.phase = 'conflict'
            return

        self.event = GradeEvidence(tuple(p.t for p in self.shifted), mean(angles), discrepancy)
        # A second step can be confirmed even before the first one settles.
        confirmed = tuple(self.shifted)
        self._abort()
        self.quiet.clear()
        self.quiet.extend(confirmed)
        self.phase, self.settle_until = 'settling', t+SETTLE_S


class TransitionGrade(GradeLowPass):
    def __init__(self, monitor):
        self.monitor = monitor
        super().__init__(SimulationConfig())

    def clear(self):
        super().clear()
        self.step_sources = None

    def update(self, signal, *, binding, t, noise):
        if self.monitor.phase == 'conflict':
            self.clear()
            return unavailable(t, 'road_slope_temporarily_conflicts_with_longitudinal_acceleration')
        point = super().update(signal, binding=binding, t=t, noise=noise)
        event = self.monitor.event
        if not point.available:
            return point
        if event is not None and event.sources[-1] == point.source_t:
            self.mean = event.mean_rad
            # Raw channel variance in percent squared, propagated through atan.
            slope = signal.value / 100.
            variance = noise.variance/(100.*(1.+slope**2))**2 / len(event.sources)
            self.variance = max(GRADE_STD_FLOOR_RAD**2, variance)
            self.step_sources = event.sources
            point = replace(point, value=self.mean, variance=self.variance, quality='sensor_filtered',
                            reason='ECU_slope_step_confirmed_at_original_aligned_sources')
        if self.step_sources:
            point = replace(point, evidence=point.evidence + ('ECU_slope_aligned_step_sources:' + str(self.step_sources),))
        return point


class TransitionBias(StandstillBiasPilot):
    def __init__(self, evidence, monitor):
        self.monitor = monitor
        super().__init__(evidence)

    def _reset_estimators(self):
        super()._reset_estimators()
        self.tracking_point = None

    def _ax(self, sample, slope, bad, wheel_yaw, wheel_ok, dt):
        t, c, e = sample.raw.t, self.config, self.evidence
        eligible = (wheel_ok and not any(bad[key] for key in ('slope', 'ax', 'speed', 'steer'))
                    and e.grade_independent_of_ax and e.wheel_applicability
                    and e.wheel_law == 'body_longitudinal_v_plus_minus_track_yaw'
                    and e.longitudinal_projection == 'grade_only_no_body_pitch'
                    and self._wheel_gate_yaw is not None and abs(self._wheel_gate_yaw) <= c.max_ax_yaw_radps
                    and abs(sample.steering_wheel_angle.value/e.steering_ratio) <= c.max_ax_steer_rad
                    and abs(atan(slope.value/100.)) <= radians(15.))
        if eligible and self.monitor.phase != 'steady':
            self._pause_ax(dt)
            self._grade_previous = (slope.source_t, atan(slope.value/100.))
            prior = self.tracking_point
            if prior is None:
                return unknown('grade_transition_without_qualified_bax_support')
            expiry = min(prior.valid_until_t, prior.source_t+BIAS_LEASE_S)
            dt_prediction = t-prior.source_t
            variance = prior.variance + c.ax_walk_mps2_sqrt_s**2*dt_prediction + (.08*dt_prediction)**2
            if t > expiry+EPS or variance > c.ax_std_cap_mps2**2:
                return unknown('grade_transition_bax_prediction_expired')
            return replace(prior, variance=variance, quality='prediction', updated=False, valid_until_t=expiry,
                reason='grade_transition_bax_bounded_prediction',
                evidence=prior.evidence + ('hold_pre_transition_bias_with_drift_bound',))
        if eligible and self.monitor.release:
            self._grade_block_until = t
        result = super()._ax(sample, slope, bad, wheel_yaw, wheel_ok, dt)
        if result.available and result.updated:
            self.tracking_point = result
        return result


class TransitionBackend(ReacquisitionBackend):
    def __init__(self, existing):
        super().__init__(existing.settings, existing.evidence, existing.slope_noise)
        self.monitor = GradeTransition()
        self.grade = TransitionGrade(self.monitor)
        self.pilot = existing.pilot
        self.pilot.accepted = TransitionBias(existing.evidence.sensors, self.monitor)
        self.monitor_identity = None

    def step(self, sample, *, road_slope, clock_id, parameters):
        identity = (SensorBinding.from_sample(sample, clock_id), sample.m3_epoch)
        if identity != self.monitor_identity:
            self.monitor = self.grade.monitor = self.pilot.accepted.monitor = GradeTransition()
            self.monitor_identity = identity
        sensors = self.evidence.sensors
        if (sensors.valid_at(identity[0], sample.raw.t) and sensors.grade_independent_of_ax
                and sensors.longitudinal_projection == 'grade_only_no_body_pitch'):
            self.monitor.update(sample, road_slope)
        out = super().step(sample, road_slope=road_slope, clock_id=clock_id, parameters=parameters)
        if self.monitor.phase != 'steady':
            out = replace(out, ax_corr=unavailable(out.t, 'ax_correction_waits_for_grade_and_bax_support'))
        return out


class GradeAxTransitionSession(ReacquisitionSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.backend = TransitionBackend(self.backend)
