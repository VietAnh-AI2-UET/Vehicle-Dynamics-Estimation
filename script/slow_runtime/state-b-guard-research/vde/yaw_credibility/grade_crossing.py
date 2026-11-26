"""Check an ECU grade transition against height gained across its boundary."""

from bisect import bisect_right
from collections import deque
from dataclasses import dataclass, replace
from math import atan, hypot, radians, sqrt, tan
from statistics import mean

from vde.bias_removal import _finite_number
from vde.lateral_calibration import SensorBinding

from .grade_altitude import (DISTANCE_STD_M, GRADE_AGREEMENT_RAD, HEIGHT_STD_M,
    AltitudeBackend, AltitudeCheckedGrade, AltitudeGate, AltitudeGradeSession, AltitudeHistory)
from .grade_ax_transition import CLUSTER_RAD, EPS, SETTLE_S, STEP_RAD, GradeEvidence


class GradeHistory:
    def __init__(self):
        self.points = deque(maxlen=80)

    def observe(self, t, slope):
        if (slope is None or slope.valid is not True or not _finite_number(slope.source_t)
                or not _finite_number(slope.value) or not 0 <= t-slope.source_t <= .03+EPS
                or abs(atan(slope.value/100.)) > radians(15.)):
            self.points.clear()
            return False
        stamp, value = slope.source_t, slope.value/100.
        if self.points:
            last, previous = self.points[-1]
            if abs(stamp-last) <= EPS and value == previous:
                return False
            if stamp <= last+EPS:
                self.points.clear()
                return False
            if abs(stamp-last-.02) > EPS:
                self.points.clear()
        self.points.append((stamp,value))
        return True

    def integrals_at(self, timestamps):
        if not self.points or timestamps[0] < self.points[0][0]-EPS or timestamps[-1] > self.points[-1][0]+EPS:
            return None
        t, y = zip(*self.points)
        cumulative = [0.]
        for i in range(len(t)-1):
            cumulative.append(cumulative[-1]+(t[i+1]-t[i])*y[i])
        result = []
        for stamp in timestamps:
            index = bisect_right(t,stamp+EPS)-1
            result.append(cumulative[index]+max(0.,stamp-t[index])*y[index])
        left = max(0,bisect_right(t,timestamps[0]+EPS)-1)
        right = bisect_right(t,timestamps[-1]+EPS)
        return result,(tuple(t[left:right]))


@dataclass(frozen=True)
class CrossingEvidence:
    onset_t: float
    position_sources: tuple
    grade_sources: tuple
    received_t: float
    valid_until_t: float
    provenance: str
    total_distance_m: float
    post_distance_m: float
    measured_rise_m: float
    old_rise_m: float
    ecu_rise_m: float
    alpha: float
    alpha_std: float
    residual_rms_m: float
    accepted: bool


def crossing_evidence(t, onset, baseline_rad, positions, slope_history):
    if not positions.fixes or positions.fixes[-1].valid_until_t < t-EPS:
        return None
    newest = positions.fixes[-1]
    fixes = [p for p in positions.fixes if newest.source_t-p.source_t <= .82+EPS]
    times = tuple(f.source_t for f in fixes)
    before = sum(stamp < onset-EPS for stamp in times)
    if len(fixes) < 6 or before < 2 or len(fixes)-before < 3:
        return None
    a, b = fixes[before-1:before+1]
    at_onset = a.distance_m + (b.distance_m-a.distance_m)*(onset-a.source_t)/(b.source_t-a.source_t)
    distance = newest.distance_m-fixes[0].distance_m
    post_distance = newest.distance_m-at_onset
    if distance < 6. or post_distance < 3.:
        return None
    integrated = slope_history.integrals_at(times)
    if integrated is None:
        return None
    area, grade_sources = integrated
    predicted = [0.]
    for i in range(len(fixes)-1):
        ds = fixes[i+1].distance_m-fixes[i].distance_m
        predicted.append(predicted[-1]+ds*(area[i+1]-area[i])/(times[i+1]-times[i]))
    baseline = [tan(baseline_rad)*(p.distance_m-fixes[0].distance_m) for p in fixes]
    difference = [p-q for p,q in zip(predicted,baseline)]
    if abs(difference[-1]) < .12:
        return None
    measured = [p.altitude_m-fixes[0].altitude_m for p in fixes]
    errors_old = [m-p for m,p in zip(measured,baseline)]
    errors_ecu = [m-p for m,p in zip(measured,predicted)]
    center, old_center = mean(difference),mean(errors_old)
    spread = sum((d-center)**2 for d in difference)
    alpha = sum((d-center)*(e-old_center) for d,e in zip(difference,errors_old))/spread
    grade_scale = max(abs(predicted[-1]),abs(baseline[-1]))/distance
    std = hypot(HEIGHT_STD_M,.02,DISTANCE_STD_M*grade_scale)/sqrt(spread)
    ecu_center = mean(errors_ecu)
    rms = sqrt(mean((e-ecu_center)**2 for e in errors_ecu))
    accepted = rms <= .085 and abs(alpha-1.) <= .55 and alpha >= .35+1.5*std
    return CrossingEvidence(onset,times,grade_sources,newest.received_t,newest.valid_until_t,newest.provenance,
        distance,post_distance,measured[-1],baseline[-1],predicted[-1],alpha,std,rms,accepted)


class CrossingGate(AltitudeGate):
    def __init__(self):
        super().__init__()
        self.history = GradeHistory()
        self.crossing = self.early = self.last_check = None
        self.early_angle = None
        self.reaffirmed = None
        self.crossing_votes = deque(maxlen=2)

    def update(self, t, slope, positions, eligible):
        self.crossing = self.last_check = self.reaffirmed = None
        fresh = self.history.observe(t,slope)
        if self.early is not None:
            self.event = self.proof = None
            self.release = False
            if not fresh or t < self.settle_until-EPS:
                return
            evidence, self.early = self.early, None
            self.last_source = slope.source_t
            new_fit = positions.fit(t,self.onset)
            angle = atan(slope.value/100.)
            if (not eligible or t > evidence.valid_until_t+EPS or abs(angle-self.early_angle) > CLUSTER_RAD
                    or new_fit is not None and abs(new_fit.angle_rad-self.early_angle) > GRADE_AGREEMENT_RAD):
                self.phase,self.reason = 'conflict','crossing_evidence_not_current_at_release'
                self.crossing_votes.clear()
                self.votes.clear()
                return
            angles = tuple(a for _,a in self.recent)
            self._reset()
            self.quiet.clear()
            self.quiet.extend(angles)
            self.release = True
            self.reaffirmed = evidence
            return

        onset = self.onset
        super().update(t,slope,positions,eligible)
        if onset != self.onset:
            self.crossing_votes.clear()
        if (not fresh or self.phase not in ('pending','conflict') or not self.persistent
                or len(self.recent)<4 or not eligible):
            return
        angles = [a for _,a in self.recent]
        center = mean(angles)
        if (max(angles)-min(angles)>CLUSTER_RAD
                or not all(abs(a-self.baseline)>=STEP_RAD and (a-self.baseline)*(center-self.baseline)>0 for a in angles)):
            return
        result = crossing_evidence(t,self.onset,self.baseline,positions,self.history)
        if result is None:
            self.crossing_votes.clear()
            return
        if not result.accepted:
            self.last_check = result
            self.crossing_votes.clear()
            return
        endpoint = result.position_sources[-1]
        if self.crossing_votes and self.crossing_votes[-1]==endpoint:
            return
        self.last_check = result
        self.crossing_votes.append(endpoint)
        if len(self.crossing_votes)<2:
            return
        self.crossing = self.early = result
        self.early_angle = center
        self.event = GradeEvidence(tuple(s for s,_ in self.recent),center,0.)
        self.phase,self.reason = 'settling','height_integral_confirms_grade_transition'
        self.settle_until = t+SETTLE_S


class CrossingGrade(AltitudeCheckedGrade):
    def update(self, signal, *, binding, t, noise):
        point = super().update(signal,binding=binding,t=t,noise=noise)
        proof = self.monitor.crossing
        if proof is not None and point.available:
            return replace(point,reason='ECU_slope_confirmed_by_crossing_height_integral',
                evidence=point.evidence+(proof.provenance,'crossing_height_sources:'+str(proof.position_sources)))
        return point


class CrossingBackend(AltitudeBackend):
    def __init__(self, old):
        super().__init__(old)
        self.grade = CrossingGrade(self.monitor)

    def step(self,sample,*,road_slope,clock_id,parameters):
        identity = SensorBinding.from_sample(sample,clock_id),sample.m3_epoch
        if identity != self.identity:
            self.identity = identity
            self.monitor = self.grade.monitor = self.pilot.accepted.monitor = CrossingGate()
            self.positions = AltitudeHistory()
        return super().step(sample,road_slope=road_slope,clock_id=clock_id,parameters=parameters)


class GradeCrossingSession(AltitudeGradeSession):
    def __init__(self,*args,**kwargs):
        super().__init__(*args,**kwargs)
        self.backend = CrossingBackend(self.backend)
