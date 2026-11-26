"""Backend-neutral research contract. No covariance padding or fake validity."""
from dataclasses import dataclass
from math import isfinite
from typing import Protocol

from .bias_feedback import FrameId


@dataclass(frozen=True)
class EstimateChannel:
    value: float | None
    valid: bool
    reason: str
    source_t: float | None = None
    information_t: float | None = None
    valid_until_t: float | None = None
    variance: float | None = None
    evidence: tuple = ()

    def __post_init__(self):
        if type(self.valid) is not bool or not self.reason:
            raise ValueError('explicit channel validity and reason required')
        if self.valid and (self.value is None or not isfinite(self.value) or self.source_t is None
                or self.information_t is None or self.valid_until_t is None
                or not all(isfinite(v) for v in (self.source_t,self.information_t,self.valid_until_t))
                or not self.information_t <= self.source_t <= self.valid_until_t or not self.evidence):
            raise ValueError('valid channel requires original source/information/expiry and evidence')
        if not self.valid and self.value is not None:
            raise ValueError('unknown channel cannot publish a numeric placeholder')
        if self.variance is not None and (not isfinite(self.variance) or self.variance < 0):
            raise ValueError('finite nonnegative conditional variance required')


def unknown(reason):return EstimateChannel(None,False,reason)


@dataclass(frozen=True)
class ParameterSnapshot:
    frame_id: FrameId
    m3_epoch: int
    clock_id: str
    owner: str
    version: int
    effective_cycle: int
    ratios: tuple
    rho_m2: float
    information_t: float
    valid_until_t: float
    source: str
    covariance: tuple | None = None
    uncertainty_scope: str = 'conditional_on_shared_state_and_regressor_not_calibrated_confidence'


@dataclass(frozen=True)
class BackendEstimate:
    frame_id: FrameId
    m3_epoch: int
    t: float
    clock_id: str
    backend: str
    reason: str
    vy: EstimateChannel
    beta: EstimateChannel
    yaw: EstimateChannel
    bank: EstimateChannel
    gravity: EstimateChannel
    ay_bias: EstimateChannel
    yaw_bias: EstimateChannel
    ax_bias: EstimateChannel
    ay_corr: EstimateChannel       # KINEMATIC acceleration, gravity removed
    specific_ay: EstimateChannel   # FORCE per mass, gravity NOT subtracted
    parameter_version_used: int
    state: tuple | None = None
    covariance: tuple | None = None
    state_names: tuple = ()
    uncertainty_scope: str = 'conditional_on_model_and_calibration_evidence'
    regression_vy: EstimateChannel | None = None  # exact evidence shared by M5 and M6

    def __post_init__(self):
        for channel in (self.vy,self.beta,self.yaw,self.bank,self.gravity,self.ay_bias,
                        self.yaw_bias,self.ax_bias,self.ay_corr,self.specific_ay):
            if channel.valid and not channel.source_t <= self.t <= channel.valid_until_t:
                raise ValueError('public channel future/stale or expired at output frame')
        if self.state is not None and (len(self.state)!=len(self.state_names)
                or self.covariance is None or len(self.covariance)!=len(self.state)):
            raise ValueError('keep native covariance/state shape, never pad legacy with zero states')
        if self.regression_vy is not None and self.regression_vy.valid:
            if not self.regression_vy.source_t<=self.t<=self.regression_vy.valid_until_t:
                raise ValueError('regression evidence source/expiry mismatch')


class StateBackend(Protocol):
    def step(self,sample,*,clock_id,parameters:ParameterSnapshot,**evidence)->BackendEstimate:...


def validate_parameter_read(snapshot,sample,clock_id,owner,nominal):
    f=sample.raw.frame_id
    if (not isinstance(snapshot,ParameterSnapshot) or snapshot.owner!=owner or snapshot.clock_id!=clock_id
        or snapshot.frame_id.session_id!=f.session_id or snapshot.frame_id.sensor_epoch!=f.sensor_epoch
        or snapshot.m3_epoch!=sample.m3_epoch or snapshot.effective_cycle>f.cycle_id
        or snapshot.rho_m2!=nominal.inertia_kgm2/nominal.mass_kg
        or not snapshot.information_t<=sample.raw.t<=snapshot.valid_until_t
        or len(snapshot.ratios)!=2 or any(not isfinite(v) or not 10.<=v<=100. for v in snapshot.ratios)):
        raise ValueError('M3 parameter authority/identity/rho/time mismatch')
