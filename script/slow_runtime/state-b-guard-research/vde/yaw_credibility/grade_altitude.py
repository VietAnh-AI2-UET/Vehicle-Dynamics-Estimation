"""Research grade corroboration using asynchronous height/distance observations."""

from collections import deque
from dataclasses import dataclass, replace
from math import atan, radians, sqrt, tan
from statistics import mean, median

from vde.bias_removal import _finite_number
from vde.lateral_calibration import SensorBinding, provenance_ok
from vde.simulation_estimates import unavailable

from .grade_ax_transition import CLUSTER_RAD, EPS, SETTLE_S, STEP_RAD, GradeEvidence, TransitionGrade
from .grade_velocity_closure import ClosureBias
from .reacquisition import ReacquisitionBackend, ReacquisitionSession


POSITION_AGE_S = .40
HEIGHT_STD_M = .035
DISTANCE_STD_M = .070
GRADE_AGREEMENT_RAD = radians(.70)


@dataclass(frozen=True)
class PositionFix:
    binding: SensorBinding
    m3_epoch: int
    source_t: float
    received_t: float
    valid_until_t: float
    distance_m: float
    altitude_m: float
    valid: bool
    provenance: str
    independent: bool

    def fault(self, binding, epoch, t):
        if self.binding != binding or type(self.m3_epoch) is not int or self.m3_epoch != epoch:
            return 'position_identity_invalid'
        if self.valid is not True or self.independent is not True or not provenance_ok(self.provenance):
            return 'position_evidence_invalid'
        if not all(_finite_number(value) for value in (self.source_t, self.received_t, self.valid_until_t,
                self.distance_m, self.altitude_m)):
            return 'position_not_finite'
        if (not 0 <= self.source_t < self.received_t <= self.valid_until_t
                or abs(t-self.received_t) > EPS or self.valid_until_t-self.source_t > POSITION_AGE_S+EPS):
            return 'position_time_invalid'
        return None


@dataclass(frozen=True)
class AltitudeFit:
    angle_rad: float
    std_rad: float
    span_m: float
    residual_rms_m: float
    source_times: tuple
    received_t: float
    valid_until_t: float
    provenance: str


class AltitudeHistory:
    def __init__(self):
        self.fixes = deque(maxlen=8)
        self.last_source = None
        self.status = 'no_packet'

    def observe(self, fix, binding, epoch, t):
        self.status = 'no_packet'
        if fix is None:
            return
        fault = fix.fault(binding, epoch, t)
        if fault is None and self.last_source is not None and fix.source_t <= self.last_source+EPS:
            fault = 'position_duplicate_or_reversed'
        if fault is not None:
            self.status = fault
            return
        self.last_source = fix.source_t
        if self.fixes:
            old = self.fixes[-1]
            if (fix.source_t-old.source_t > .21+EPS or fix.distance_m <= old.distance_m
                    or old.provenance != fix.provenance):
                self.fixes.clear()
        self.fixes.append(fix)
        self.status = 'position_accepted'

    def fit(self, t, start=-1.):
        if not self.fixes or self.fixes[-1].valid_until_t < t-EPS:
            return None
        last = self.fixes[-1]
        points = [p for p in self.fixes if p.source_t >= start-EPS and last.source_t-p.source_t <= .82+EPS]
        if len(points) < 6 or points[-1].distance_m-points[0].distance_m < 6.:
            return None
        x0, h0 = mean(p.distance_m for p in points), mean(p.altitude_m for p in points)
        spread = sum((p.distance_m-x0)**2 for p in points)
        slope = sum((p.distance_m-x0)*(p.altitude_m-h0) for p in points)/spread
        rms = sqrt(mean((p.altitude_m-h0-slope*(p.distance_m-x0))**2 for p in points))
        std = max(radians(.12), sqrt((HEIGHT_STD_M**2+(slope*DISTANCE_STD_M)**2)/spread)/(1+slope**2))
        if rms > .085 or std > radians(.50) or abs(atan(slope)) > radians(15.):
            return None
        return AltitudeFit(atan(slope), std, points[-1].distance_m-points[0].distance_m, rms,
                           tuple(p.source_t for p in points), last.received_t, last.valid_until_t, last.provenance)


@dataclass(frozen=True)
class GradeAgreement:
    target_t: float
    onset_t: float
    road_slope_source_times: tuple
    road_slope_rad: float
    altitude: AltitudeFit
    agreeing_altitude_endpoints: tuple


class AltitudeGate:
    def __init__(self):
        self.quiet = deque(maxlen=15)
        self.recent = deque(maxlen=4)
        self.votes = deque(maxlen=2)
        self.last_source = None
        self.phase, self.reason = 'steady', 'steady'
        self.onset = self.baseline = self.settle_until = None
        self.confirmed = None
        self.event = self.proof = None
        self.release = self.persistent = False

    def _reset(self):
        self.phase, self.reason = 'steady', 'steady'
        self.onset = self.baseline = self.settle_until = None
        self.confirmed = None
        self.recent.clear()
        self.votes.clear()
        self.persistent = False

    def update(self, t, slope, positions, eligible):
        self.event = self.proof = None
        self.release = False
        if (slope is None or slope.valid is not True or not _finite_number(slope.value)
                or not _finite_number(slope.source_t) or not 0. <= t-slope.source_t <= .03+EPS):
            return
        stamp, angle = slope.source_t, atan(slope.value/100.)
        if self.last_source is not None and stamp <= self.last_source+EPS:
            return
        if self.last_source is not None and stamp-self.last_source > .021+EPS:
            self.recent.clear()
            self.votes.clear()
            if self.phase == 'steady':
                self.quiet.clear()
        self.last_source = stamp
        if abs(angle) > radians(15.):
            return
        if self.phase == 'settling':
            if t < self.settle_until-EPS:
                return
            fit = positions.fit(t, self.onset)
            if fit is None or abs(fit.angle_rad-self.confirmed.road_slope_rad) > GRADE_AGREEMENT_RAD:
                self.phase, self.reason = 'conflict', 'altitude_support_lost_before_release'
                self.votes.clear()
                return
            cluster = tuple(self.recent)
            self._reset()
            self.quiet.clear()
            self.quiet.extend(value for _, value in cluster)
            self.release = True
            return
        if self.phase == 'steady':
            center = median(self.quiet) if len(self.quiet) >= 7 else None
            if not eligible or center is None or abs(angle-center) < STEP_RAD:
                self.quiet.append(angle)
                return
            self.phase, self.reason = 'pending', 'waiting_for_altitude_window'
            self.baseline, self.onset = center, stamp
        self.recent.append((stamp, angle))
        if not self.persistent and abs(angle-self.baseline) < STEP_RAD:
            self._reset()
            self.quiet.append(angle)
            return
        if len(self.recent) < 4 or not eligible:
            return
        votes = [a for _, a in self.recent]
        target = mean(votes)
        returned = all(abs(a-self.baseline) <= radians(.5) for a in votes)
        moved = (max(votes)-min(votes) <= CLUSTER_RAD
                 and all(abs(a-self.baseline) >= STEP_RAD and (a-self.baseline)*(target-self.baseline)>0
                         for a in votes))
        if not (moved or self.persistent and returned):
            return
        self.persistent = True
        fit = positions.fit(t, self.onset)
        if fit is None:
            self.votes.clear()
            return
        if abs(fit.angle_rad-target) > GRADE_AGREEMENT_RAD:
            self.phase, self.reason = 'conflict', 'altitude_disagrees_with_road_slope'
            self.votes.clear()
            return
        end = fit.source_times[-1]
        if self.votes and self.votes[-1] == end:
            return
        self.votes.append(end)
        if len(self.votes) < 2:
            return
        sources = tuple(s for s,_ in self.recent)
        self.proof = self.confirmed = GradeAgreement(t, self.onset, sources, target, fit, tuple(self.votes))
        self.event = GradeEvidence(sources, target, 0.)
        self.phase, self.reason = 'settling', 'altitude_confirms_road_slope'
        self.settle_until = t+SETTLE_S


class AltitudeCheckedGrade(TransitionGrade):
    def update(self, signal, *, binding, t, noise):
        if self.monitor.phase in ('pending', 'conflict'):
            self.clear()
            return unavailable(t, self.monitor.reason)
        point = super().update(signal, binding=binding, t=t, noise=noise)
        proof = self.monitor.proof
        if point.available and proof is not None:
            point = replace(point, reason='ECU_slope_confirmed_by_height_over_distance',
                evidence=point.evidence+(proof.altitude.provenance,
                'altitude_grade_sources:'+str(proof.altitude.source_times)))
        return point


class AltitudeBackend(ReacquisitionBackend):
    def __init__(self, old):
        super().__init__(old.settings, old.evidence, old.slope_noise)
        self.identity = self.fix = None
        self.pilot = old.pilot
        self.monitor = AltitudeGate()
        self.positions = AltitudeHistory()
        self.grade = AltitudeCheckedGrade(self.monitor)
        self.pilot.accepted = ClosureBias(old.evidence.sensors, self.monitor)

    def step(self, sample, *, road_slope, clock_id, parameters):
        binding = SensorBinding.from_sample(sample, clock_id)
        identity = binding, sample.m3_epoch
        if self.identity != identity:
            self.identity = identity
            self.monitor = self.grade.monitor = self.pilot.accepted.monitor = AltitudeGate()
            self.positions = AltitudeHistory()
        t = sample.raw.t
        self.positions.observe(self.fix, binding, sample.m3_epoch, t)
        ax, e = self.pilot.accepted, self.evidence.sensors
        steer, speed = sample.steering_wheel_angle, sample.raw.ego.v
        eligible = (steer.valid is True and _finite_number(steer.value) and _finite_number(steer.source_t)
            and 0 <= t-steer.source_t <= .03+EPS and abs(steer.value/e.steering_ratio) <= ax.config.max_ax_steer_rad
            and speed.valid is True and _finite_number(speed.value) and speed.value >= 3.
            and ax._wheel_gate_yaw is not None and abs(ax._wheel_gate_yaw) <= ax.config.max_ax_yaw_radps)
        if e.valid_at(binding, t):
            self.monitor.update(t, road_slope, self.positions, eligible)
        out = super().step(sample, road_slope=road_slope, clock_id=clock_id, parameters=parameters)
        if self.monitor.phase != 'steady':
            out = replace(out, ax_corr=unavailable(t, 'ax_correction_waits_for_altitude_agreement_and_bias'))
        return out


class AltitudeGradeSession(ReacquisitionSession):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.backend = AltitudeBackend(self.backend)

    def step(self, sample, road_slope, *, fix=None):
        self.backend.fix = fix
        try:
            return super().step(sample, road_slope)
        finally:
            self.backend.fix = None
