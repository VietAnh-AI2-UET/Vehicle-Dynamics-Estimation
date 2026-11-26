"""Causal historical-correction validation, never a current measurement.

Later data only qualifies a frozen past estimate; it never changes its mean,
covariance, source timestamp or calibration information time. No file/GT I/O.
"""
from collections import deque
from dataclasses import dataclass,replace
from math import isfinite
from statistics import median


class SourceAwareRoadGuard:
    """Same variation budget, comparable DISTINCT-source support at50/100Hz.

    Median is a predicate only. Its variance is not divided by sample count.
    """
    def __init__(self,config,min_sources=15):
        if type(min_sources) is not int or min_sources<15:raise ValueError('distinct source budget required')
        self.c,self.min_sources=config,min_sources;self.clear()

    def clear(self):
        self.raw=deque();self.smooth=deque();self.last_source=None
        self.last_suspect=self.detected_t=None

    def update(self,t,source,gravity):
        c=self.c
        if source is None or not all(isfinite(v) for v in (t,source,gravity)) or not 0<=t-source<=.05+1e-9:
            self.clear();return False,'road_information_unavailable',None
        if self.last_source is not None and source<self.last_source:
            self.clear();return False,'road_information_regressed',None
        if self.last_source is None or source>self.last_source:
            self.raw.append((source,gravity));self.last_source=source
            while len(self.raw)>self.min_sources and source-self.raw[0][0]>c.median_span_s+1e-9:self.raw.popleft()
            if len(self.raw)>=self.min_sources and source-self.raw[0][0]>=c.median_span_s-1e-9:
                self.smooth.append((source,median(v[1] for v in self.raw)))
        while self.smooth and source-self.smooth[0][0]>c.variation_span_s+1e-9:self.smooth.popleft()
        if not self.smooth:return False,'road_distinct_source_support_pending',None
        variation=max(v[1] for v in self.smooth)-min(v[1] for v in self.smooth)
        if variation>c.gravity_variation_limit:
            if self.last_suspect is None or t-self.last_suspect>c.cooldown_s:self.detected_t=t
            self.last_suspect=t
            return False,'road_or_model_variation_suspected',variation
        if self.last_suspect is not None and t-self.last_suspect<c.cooldown_s:
            return False,'road_or_model_cooldown',variation
        if self.smooth[-1][0]-self.smooth[0][0]<c.quiet_span_s-1e-9:
            return False,'road_quiet_support_pending',variation
        return True,'road_temporally_quiet_conditional',variation


@dataclass(frozen=True)
class CorrectionCandidate:
    frame_id: object
    m3_epoch: int
    clock_id: str
    target_t: float
    source_t: float
    value: float | None
    variance: float | None
    correction_covariance: tuple | None
    information_t: float | None
    target_state_information_t: float | None
    target_state_valid_until_t: float | None
    lease_until_t: float | None
    parameter_version: int
    evidence: tuple
    reason: str
    calibration_id: str | None=None

    @property
    def identity(self):return (self.frame_id.session_id,self.frame_id.sensor_epoch,self.m3_epoch,self.clock_id)


@dataclass(frozen=True)
class ValidatedCorrection:
    target_frame_id: object
    m3_epoch: int
    clock_id: str
    target_t: float
    source_t: float
    information_t: float | None
    target_state_information_t: float | None
    target_state_valid_until_t: float | None
    available_t: float
    validation_start_t: float | None
    validation_end_t: float | None
    expires_t: float | None
    value: float | None
    variance: float | None
    correction_covariance: tuple | None
    valid: bool
    reason: str
    parameter_version: int
    evidence: tuple
    validity_scope: str='historical_target_only;conditional_bank_only_model;not_current_control_input'
    calibration_id: str | None=None

    def __post_init__(self):
        if type(self.valid) is not bool or not self.reason:raise ValueError('explicit packet validity/reason required')
        if self.available_t<self.target_t:
            raise ValueError('publication must be causal')
        if self.valid:
            if (self.value is None or self.variance is None or self.correction_covariance is None or not self.evidence or not self.calibration_id
                or not all(v is not None and isfinite(v) for v in (self.value,self.variance,self.available_t,self.source_t,self.target_t,
                    self.information_t,self.target_state_information_t,self.target_state_valid_until_t,
                    self.validation_start_t,self.validation_end_t,self.expires_t))
                or self.variance<0 or not self.information_t<=self.source_t<=self.target_t
                or not self.target_state_information_t<=self.target_t<=self.target_state_valid_until_t
                or not self.target_t<=self.validation_end_t<=self.available_t<=self.expires_t
                or self.validation_start_t>self.target_t):
                raise ValueError('valid historical correction requires separate target/availability/evidence/expiry')
            cc=self.correction_covariance
            if len(cc)!=3 or any(len(row)!=3 or any(not isfinite(v) for v in row) for row in cc):
                raise ValueError('retain native rawAY/gravity/bias covariance3D')
            weights=(1.,-1.,-1.)
            variance=sum(weights[i]*cc[i][j]*weights[j] for i in range(3) for j in range(3))
            if variance < -1e-10 or abs(variance-self.variance)>1e-8:
                raise ValueError('do not shrink or drop correction covariance cross terms')
        elif self.value is not None or self.variance is not None or self.correction_covariance is not None:
            raise ValueError('invalid historical correction cannot publish numeric placeholders')


class LagCorrectionValidator:
    def __init__(self,lag_s):
        if not isfinite(lag_s) or lag_s<=0 or abs(lag_s/.01-round(lag_s/.01))>1e-9:
            raise ValueError('positive whole-frame validation lag required')
        self.lag_s=lag_s;self.pending=deque();self.identity=None;self.last_t=None;self.last_alarm=None

    def invalidate_pending(self,reason):
        self.pending=deque(replace(c,value=None,variance=None,correction_covariance=None,reason=reason) for c in self.pending)

    def clear(self):
        dropped=tuple((c.frame_id,c.m3_epoch,c.clock_id,c.target_t) for c in self.pending)
        self.pending.clear();self.last_alarm=None;self.last_t=None
        return dropped

    def push(self,candidate,*,release_ok,release_reason,validation_end_t,release_until_t,alarm_t=None,hard_invalid=False):
        now=candidate.target_t;dropped=()
        if self.identity!=candidate.identity:
            dropped=self.clear();self.identity=candidate.identity
        if self.last_t is not None and abs(now-self.last_t-.01)>1e-9:
            dropped+=self.clear();hard_invalid=True
        self.last_t=now
        if hard_invalid:self.invalidate_pending('validation_continuity_lost')
        if alarm_t is not None and alarm_t!=self.last_alarm:
            self.invalidate_pending('quarantined_by_later_road_evidence');self.last_alarm=alarm_t
        self.pending.append(candidate)
        if now-self.pending[0].target_t<self.lag_s-1e-9:return None,dropped
        past=self.pending.popleft()
        if abs(now-past.target_t-self.lag_s)>1e-9:raise ValueError('never silently change publication lag')
        valid=(past.value is not None and release_ok and not hard_invalid
            and past.identity==candidate.identity and past.lease_until_t is not None and now<=past.lease_until_t
            and validation_end_t is not None and past.target_t<=validation_end_t<=now
            and release_until_t is not None and now<=release_until_t)
        reason=('historical_correction_validated' if valid else past.reason if past.value is None else
                'historical_lease_expired' if past.lease_until_t is not None and now>past.lease_until_t else release_reason)
        expires=min(past.lease_until_t,release_until_t) if valid else None
        evidence=past.evidence+(f'validation-window:{past.target_t:.9f}:{validation_end_t:.9f}',) if valid else past.evidence
        return ValidatedCorrection(past.frame_id,past.m3_epoch,past.clock_id,past.target_t,past.source_t,
            past.information_t,past.target_state_information_t,past.target_state_valid_until_t,now,
            past.target_t if validation_end_t is not None else None,validation_end_t,expires,
            past.value if valid else None,past.variance if valid else None,past.correction_covariance if valid else None,
            valid,reason,past.parameter_version,evidence,calibration_id=past.calibration_id),dropped
