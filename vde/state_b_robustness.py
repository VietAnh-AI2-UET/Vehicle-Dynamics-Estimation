"""Opt-in STATE-B2: declared-noise stop qualification and spike quarantine.

Original ego packets and physical speed limits are unchanged. A temporal
mean upper bound is conditional on the declared noise/correlation model,
not proof of zero physical motion. No sensor/reference/file dependencies.
"""
from collections import deque
from dataclasses import dataclass
from math import sqrt
from statistics import median

from .bias_removal import (
    GateResult, GateReason, GateState, Signal, StandstillGate, YawBiasInitializer,
    _finite_number, _signal_reason,
)
from .lateral_calibration import LateralCalibrationManager, SensorBinding, provenance_ok
from .road_tilt_observer import CalibratedRoadStateEstimator, RoadTiltObserver


@dataclass(frozen=True)
class StartupNoiseContract:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    speed_sigma_mps: float
    wheel_sigma_mps: float
    correlation_bound: float
    provenance: str

    def __post_init__(self):
        if (not isinstance(self.binding,SensorBinding) or not provenance_ok(self.provenance)
                or not all(_finite_number(x) for x in (self.information_t,self.valid_until_t,
                    self.speed_sigma_mps,self.wheel_sigma_mps,self.correlation_bound))
                or self.valid_until_t<self.information_t
                or min(self.speed_sigma_mps,self.wheel_sigma_mps)<0
                or not 0<=self.correlation_bound<1):
            raise ValueError("explicit finite speed noise and sensor binding required")


class NoiseAwareStandstillGate:
    """Gate interface with bounded temporal speed evidence, not modified raw v.

    Each original channel is checked for health/time/hold continuity first.
    The unchanged gate tests per-channel |mean|+3*declared_SE upper bounds
    against its original entry/exit speed limits, and tests ORIGINAL gyro.
    """
    def __init__(self,config,noise:StartupNoiseContract):
        self.config,self.noise=config,noise
        self.reset()

    def reset(self):
        self._base=StandstillGate(self.config)
        self._windows={n:deque(maxlen=31) for n in ('v','v_fl','v_fr','v_rl','v_rr')}
        self._previous={};self._last_t=None;self.diagnostics={}
        self._result=self._base.result
        return self._result

    @property
    def result(self):return self._result

    def _close(self,reason,signal=None,*,clear=True):
        if clear:
            for w in self._windows.values():w.clear()
            self._base.reset()
        self._result=GateResult(GateState.CLOSED,False,reason,signal,0.,0,0.,None,None)
        return self._result

    def update(self,sample):
        t,cfg=sample.t,self.config
        if not _finite_number(t):return self._close(GateReason.NON_FINITE,'t')
        if self._last_t is not None and (t<=self._last_t or t-self._last_t>cfg.max_step_s+1e-9):
            return self._close(GateReason.TIME_NON_MONOTONIC if t<=self._last_t else GateReason.TIME_GAP,'t')
        self._last_t=t
        if not self.noise.information_t<=t<=self.noise.valid_until_t:
            return self._close(GateReason.INVALID,'noise_contract')
        if sample.wheels is None or len(sample.wheels)!=4:
            return self._close(GateReason.MISSING,'wheels')
        channels={'standstill':sample.standstill,'r':sample.r,'v':sample.v}
        channels.update(zip(('v_fl','v_fr','v_rl','v_rr'),sample.wheels))
        for name,s in channels.items():
            age=cfg.standstill_max_age_s if name=='standstill' else cfg.yaw_max_age_s if name=='r' else cfg.speed_max_age_s
            reason=_signal_reason(name,s,t,age,self._previous.get(name))
            if reason:return self._close(reason,name)
        for name,s in channels.items():self._previous[name]=(s.source_t,s.value)
        if sample.standstill.value is not True:return self._close(GateReason.STANDSTILL_FALSE,'standstill')
        speed_signals={name:channels[name] for name in self._windows}
        # Gross single-channel motion and coherent multi-channel motion reject
        # immediately; neither guard supplies a zero/repaired sensor value.
        for name,s in speed_signals.items():
            sigma=self.noise.speed_sigma_mps if name=='v' else self.noise.wheel_sigma_mps
            exit_limit=cfg.vehicle_exit_mps if name=='v' else cfg.wheel_exit_mps
            if abs(s.value)>exit_limit+6*sigma:
                return self._close(GateReason.VEHICLE_MOTION if name=='v' else GateReason.WHEEL_MOTION,name)
        if median(abs(s.value) for s in speed_signals.values())>min(cfg.vehicle_exit_mps,cfg.wheel_exit_mps):
            return self._close(GateReason.VEHICLE_MOTION,'coherent_speed')
        bounds={};details={}
        for name,s in speed_signals.items():
            w=self._windows[name]
            if not w or s.source_t>w[-1].source_t:w.append(s)
        for name,s in speed_signals.items():
            w=self._windows[name]
            if len(w)<31 or w[-1].source_t-w[0].source_t<.6-1e-9:
                self.diagnostics=dict(reason='speed_window_warmup',channel=name,samples=len(w))
                return self._close(GateReason.YAW_WARMUP,'speed_window',clear=False)
            sigma=self.noise.speed_sigma_mps if name=='v' else self.noise.wheel_sigma_mps
            center=sum(x.value for x in w)/len(w)
            location=median(x.value for x in w)
            scale=1.4826*median(abs(x.value-location) for x in w)
            if scale>2*sigma+1e-12:
                return self._close(GateReason.INVALID,'noise_scale_'+name,clear=False)
            se=sigma*sqrt((1+self.noise.correlation_bound)/(1-self.noise.correlation_bound)/len(w))
            upper=abs(center)+3*se
            bounds[name]=Signal(upper,True,w[-1].source_t)
            details[name]=dict(first_t=w[0].source_t,last_t=w[-1].source_t,n=len(w),
                               mean=center,declared_se=se,upper_abs_speed=upper,mad_scale=scale)
        self.diagnostics=dict(reason='declared_noise_speed_bound',channels=details,
                              noise_information_t=self.noise.information_t,provenance=self.noise.provenance)
        derived=type(sample)(t,sample.standstill,bounds['v'],sample.r,
                            tuple(bounds[n] for n in ('v_fl','v_fr','v_rl','v_rr')))
        self._result=self._base.update(derived)
        return self._result


class NoiseAwareCalibrationManager(LateralCalibrationManager):
    def __init__(self,config,noise):
        self.noise=noise
        super().__init__(config)

    def _restart(self):
        super()._restart()
        self._gate=NoiseAwareStandstillGate(self.config.standstill,self.noise)


class NoiseAwareYawInitializer(YawBiasInitializer):
    def __init__(self,config,noise):
        self.noise=noise
        super().__init__(config)

    def reset(self,reason='explicit'):
        super().reset(reason)
        self._gate=NoiseAwareStandstillGate(self.config.gate,self.noise)


class QuarantinedRoadTiltObserver(RoadTiltObserver):
    def __init__(self,config):
        self._jump_candidates=deque(maxlen=3)
        super().__init__(config)

    def _clear(self):
        super()._clear()
        self._jump_candidates.clear()

    def _residual_action(self,residual,source_t,fresh):
        if self._gravity is None or abs(residual-self._gravity.value)<=self.config.jump_reset_mps2:
            self._jump_candidates.clear()
            return 'accept'
        direction=1 if residual>self._gravity.value else -1
        if self._jump_candidates and (direction!=self._jump_candidates[-1][1]
                or source_t-self._jump_candidates[-1][0]>.06+1e-9):
            self._jump_candidates.clear()
        if not self._jump_candidates or source_t>self._jump_candidates[-1][0]:
            self._jump_candidates.append((source_t,direction))
        if len(self._jump_candidates)==3 and source_t-self._jump_candidates[0][0]<=.06+1e-9:
            return 'reset'
        return 'quarantine'


class RobustRoadStateEstimator(CalibratedRoadStateEstimator):
    """Explicit research ablation switches; defaults opt into both additions."""
    def __init__(self,calibration_config,yaw_initializer_config,tilt_config,noise_contract,
                 *,startup=True,quarantine=True):
        if not isinstance(noise_contract,StartupNoiseContract):
            raise ValueError('declared speed-noise contract required; no default zero')
        self.noise_contract=noise_contract;self.startup=startup
        super().__init__(calibration_config,yaw_initializer_config,tilt_config)
        if startup:self.calibration=NoiseAwareCalibrationManager(calibration_config,noise_contract)
        if quarantine:self.observer=QuarantinedRoadTiltObserver(tilt_config)

    def _make_yaw_initializer(self):
        return (NoiseAwareYawInitializer(self._yaw_config,self.noise_contract) if self.startup
                else super()._make_yaw_initializer())

    def update(self,sample,*,clock_id,level_evidence=None,quasi_steady=None,roll_projection=None):
        n=self.noise_contract
        if self.startup and (SensorBinding.from_sample(sample,clock_id)!=n.binding
                or not n.information_t<=sample.raw.t<=n.valid_until_t):
            self.calibration.revoke('noise_contract_identity_or_time_invalid')
        return super().update(sample,clock_id=clock_id,level_evidence=level_evidence,
                              quasi_steady=quasi_steady,roll_projection=roll_projection)
