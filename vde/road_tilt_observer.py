"""Conditional kinematic tilt/bank observer; no M3 state or truth input.

An independent level calibration removes bias ambiguity. A declared bound on
vy_dot is still needed in motion. Stability checks cannot prove that bound.
Total tilt is not road bank unless independent roll/projection evidence is
also supplied. The observer never treats unknown body roll as zero.
"""
from collections import deque
from dataclasses import dataclass
from math import asin, radians, sin
from statistics import median

from .bias_removal import Signal, YawBiasInitializer, _finite_number
from .excitation_adapter import DeclaredLateralCorrection
from .excitation_gate import GateInput, InputStatus, Correction
from .lateral_calibration import (
    CalibrationConfig, CalibrationResult, CalibrationState, LateralCalibrationManager,
    SensorBinding, provenance_ok,
)


@dataclass(frozen=True)
class QuasiSteadyEvidence:
    binding: SensorBinding
    information_t: float
    valid_until_t: float
    max_abs_vy_dot_mps2: float
    approved: bool
    provenance: str


@dataclass(frozen=True)
class RollProjectionEvidence:
    binding: SensorBinding
    kind: str  # documented_bank_only_sensor OR independent_body_roll
    body_roll_rad: Signal
    valid_until_t: float
    provenance: str


@dataclass(frozen=True)
class YawCalibrationCertificate:
    binding: SensorBinding
    calibration_id: str
    bias: Signal
    information_t: float
    valid_until_t: float
    provenance: str


@dataclass(frozen=True)
class YawCorrectionEvidence:
    frame_id: object
    m3_epoch: int
    coordinate_contract: str
    clock_id: str
    channel: GateInput
    calibration: YawCalibrationCertificate | None = None


@dataclass(frozen=True)
class TiltConfig:
    steering_ratio: float
    gravity_mps2: float = 9.81
    window_s: float = 1.
    min_span_s: float = .98
    min_samples: int = 40
    sample_max_age_s: float = .03
    yaw_correction_max_age_s: float = .2
    yaw_calibration_max_age_s: float = 120.
    max_skew_s: float = .02
    speed_range_mps: float = .5
    yaw_range_radps: float = .015
    road_steer_range_rad: float = .005
    max_mad_scale_mps2: float = .12
    max_half_shift_mps2: float = .12
    jump_reset_mps2: float = .25
    max_tilt_rad: float = radians(15.)
    max_declared_vy_dot_mps2: float = .05

    def __post_init__(self):
        for name,v in vars(self).items():
            if name == "min_samples":
                if type(v) is not int or v < 3:
                    raise ValueError("at least 3 distinct observations required")
            elif not _finite_number(v) or v <= 0:
                raise ValueError("finite positive tilt configuration required")
        if self.max_tilt_rad >= radians(90.) or self.min_span_s > self.window_s:
            raise ValueError("valid small-angle/window domain required")


@dataclass(frozen=True)
class TiltResult:
    frame_id: object
    m3_epoch: int
    t: float
    tilt_rad: float | None
    bank_rad: float | None
    body_roll_rad: float | None
    gravity_projection: Signal | None
    corrected_ay: DeclaredLateralCorrection | None
    reason: str
    bank_reason: str
    calibration_id: str | None
    calibration_information_t: float | None
    observation_source_t: float | None
    support_start_t: float | None
    support_end_t: float | None
    samples: int
    assumptions: tuple[str, ...]
    roll_information_t: float | None
    motion_information_t: float | None
    evidence_provenance: tuple[str, ...]


class RoadTiltObserver:
    def __init__(self, config: TiltConfig):
        self.config = config
        self._identity = self._frame = self._calibration_id = None
        self._window = deque(maxlen=201)
        self._sources = {}
        self._gravity = None

    def _clear(self):
        self._window.clear()
        self._gravity = None

    def _residual_action(self, residual, source_t, fresh):
        """Default preserves STATE-B1; research subclasses may quarantine."""
        if self._gravity is not None and abs(residual-self._gravity.value)>self.config.jump_reset_mps2:
            return "reset"
        return "accept"

    def update(self, sample, *, clock_id, calibration: CalibrationResult,
               corrected_yaw: YawCorrectionEvidence | None = None, quasi_steady=None, roll_projection=None):
        raw, cfg = sample.raw, self.config
        binding = SensorBinding.from_sample(sample, clock_id)
        cert = calibration.certificate if isinstance(calibration, CalibrationResult) else None
        identity = (binding, sample.m3_epoch)

        def result(reason, tilt=None, bank=None, body_roll=None, gravity=None, declaration=None,
                   bank_reason="tilt_unavailable", assumptions=()):
            roll_used = bank is not None and isinstance(roll_projection,RollProjectionEvidence)
            motion_used = tilt is not None and isinstance(quasi_steady,QuasiSteadyEvidence) and not calibration.standstill_qualified
            provenance = ((cert.provenance,) if cert else ())
            if roll_used: provenance += (roll_projection.provenance,)
            if motion_used: provenance += (quasi_steady.provenance,)
            return TiltResult(raw.frame_id, sample.m3_epoch, raw.t, tilt, bank, body_roll, gravity,
                declaration, reason, bank_reason, cert.calibration_id if cert else None,
                cert.information_t if cert else None, gravity.source_t if gravity else None,
                self._window[0]['t'] if self._window else None,
                self._window[-1]['t'] if self._window else None, len(self._window), assumptions,
                roll_projection.body_roll_rad.source_t if roll_used else None,
                quasi_steady.information_t if motion_used else None,provenance)

        if identity != self._identity or (cert.calibration_id if cert else None) != self._calibration_id:
            self._clear()
            self._sources.clear()
            self._identity, self._calibration_id = identity, cert.calibration_id if cert else None
            self._frame = None
        if (not _finite_number(raw.t) or raw.ego.t != raw.t
                or self._frame is not None and (raw.frame_id.cycle_id != self._frame[0]+1
                    or abs(raw.t-self._frame[1]-.01) > 1e-9)):
            self._clear()
            self._frame = None
            return result("frame_discontinuity")
        self._frame = (raw.frame_id.cycle_id, raw.t)
        if (not isinstance(calibration,CalibrationResult) or calibration.frame_id!=raw.frame_id
                or calibration.m3_epoch!=sample.m3_epoch or calibration.t!=raw.t):
            self._clear()
            return result("calibration_qualification_frame_mismatch")
        if (cert is None or calibration.state is not CalibrationState.READY or cert.binding != binding
                or raw.t > cert.valid_until_t or cert.issued_t > raw.t
                or not provenance_ok(cert.provenance)):
            self._clear()
            return result("independent_bias_calibration_unavailable")
        ay = raw.ay
        signals = {"ay":ay}
        stopped = calibration.standstill_qualified
        dynamic_ay, yaw, speed, steer = 0., 0., 0., 0.
        if not stopped:
            q = quasi_steady
            if (not isinstance(q, QuasiSteadyEvidence) or q.binding != binding or q.approved is not True
                    or not all(_finite_number(v) for v in
                               (q.information_t,q.valid_until_t,q.max_abs_vy_dot_mps2))
                    or not q.information_t <= raw.t <= q.valid_until_t
                    or not 0 <= q.max_abs_vy_dot_mps2 <= cfg.max_declared_vy_dot_mps2
                    or not provenance_ok(q.provenance)):
                self._clear()
                return result("quasi_steady_constraint_unavailable")
            packet = corrected_yaw
            if (not isinstance(packet,YawCorrectionEvidence) or packet.frame_id!=raw.frame_id
                    or type(packet.m3_epoch) is not int or packet.m3_epoch!=sample.m3_epoch
                    or packet.coordinate_contract!=raw.coordinate_contract or packet.clock_id!=clock_id):
                self._clear()
                return result("yaw_evidence_identity_mismatch_or_unavailable")
            y = packet.channel
            r = raw.ego.r
            if (not isinstance(y, GateInput) or y.status is not InputStatus.YAW_BIAS_REMOVED
                    or y.correction is None or y.correction.approved is not True
                    or y.signal is None or r is None or r.valid is not True
                    or not all(_finite_number(v) for v in
                               (r.value,y.correction.offset,y.correction.information_t))
                    or y.signal.source_t != r.source_t
                    or y.signal.value != r.value-y.correction.offset):
                self._clear()
                return result("approved_yaw_correction_unavailable")
            yc = packet.calibration
            if yc is None:
                yaw_age_ok = 0 <= raw.t-y.correction.information_t <= cfg.yaw_correction_max_age_s
            else:
                yaw_age_ok = (isinstance(yc,YawCalibrationCertificate) and yc.binding==binding
                    and isinstance(yc.bias,Signal) and yc.bias.valid is True
                    and all(_finite_number(v) for v in
                            (yc.bias.value,yc.bias.source_t,yc.information_t,yc.valid_until_t))
                    and provenance_ok(yc.provenance) and raw.t<=yc.valid_until_t
                    and yc.bias.source_t<=r.source_t and yc.information_t==y.correction.information_t
                    and yc.bias.value==y.correction.offset
                    and 0<=raw.t-yc.information_t<=cfg.yaw_calibration_max_age_s)
            if not yaw_age_ok:
                self._clear()
                return result("yaw_calibration_or_live_evidence_expired")
            signals.update(v=raw.ego.v, yaw=y.signal, steer=sample.steering_wheel_angle)
        for name,s in signals.items():
            if (not isinstance(s,Signal) or s.valid is not True or not _finite_number(s.value)
                    or not _finite_number(s.source_t) or not 0 <= raw.t-s.source_t <= cfg.sample_max_age_s):
                self._clear()
                return result(name+"_unavailable_invalid_or_stale")
            previous = self._sources.get(name)
            if previous and (s.source_t < previous.source_t
                    or s.source_t == previous.source_t and s.value != previous.value):
                self._clear()
                self._sources.clear()
                return result("source_discontinuity")
        if ay.source_t < cert.issued_t:
            self._clear()
            return result("calibration_not_effective_at_raw_time")
        if not stopped:
            if quasi_steady.information_t > min(s.source_t for s in signals.values()):
                self._clear()
                return result("motion_constraint_not_effective_at_raw_time")
            speed, yaw = raw.ego.v.value, corrected_yaw.channel.signal.value
            steer = sample.steering_wheel_angle.value/cfg.steering_ratio
            if speed < 3.:
                self._clear()
                return result("moving_speed_outside_domain")
            dynamic_ay = speed*yaw
        times = tuple(s.source_t for s in signals.values())
        if max(times)-min(times)>cfg.max_skew_s+1e-9:
            self._clear()
            return result("input_skew_exceeded")
        # Retain original values for continuity even when a held speed prevents
        # admitting this observation. Held channels never create new evidence.
        for name,s in signals.items():
            self._sources[name] = s
        if self._window and self._window[-1]['stopped'] != stopped:
            self._clear()
        fresh = not self._window or (len(times) == len(self._window[-1]['times'])
                and all(a>b for a,b in zip(times,self._window[-1]['times'])))
        residual = ay.value-cert.bias.value-dynamic_ay
        if not _finite_number(residual):
            self._clear()
            return result("nonfinite_gravity_residual")
        action = self._residual_action(residual,ay.source_t,fresh)
        if action == "quarantine":
            return result("gravity_residual_quarantined")
        if action == "reset":
            self._clear()
            fresh = True
        if fresh:
            self._window.append(dict(t=ay.source_t,times=times,stopped=stopped,
                residual=residual,speed=speed,yaw=yaw,steer=steer))
        while self._window and ay.source_t-self._window[0]['t'] > cfg.window_s+1e-9:
            self._window.popleft()
        if (len(self._window)<cfg.min_samples
                or self._window[-1]['t']-self._window[0]['t']<cfg.min_span_s-1e-9):
            return result("tilt_window_warmup")
        for name,limit in (("speed",cfg.speed_range_mps),("yaw",cfg.yaw_range_radps),
                           ("steer",cfg.road_steer_range_rad)):
            values = [r[name] for r in self._window]
            if max(values)-min(values)>limit:
                self._gravity = None
                return result("motion_not_quasi_steady_"+name)
        values = [r['residual'] for r in self._window]
        center = median(values)
        scale = 1.4826*median(abs(v-center) for v in values)
        half = len(values)//2
        if scale>cfg.max_mad_scale_mps2 or abs(median(values[:half])-median(values[half:]))>cfg.max_half_shift_mps2:
            self._gravity = None
            return result("gravity_residual_unsettled")
        if abs(center)>cfg.gravity_mps2*sin(cfg.max_tilt_rad):
            self._gravity = None
            return result("tilt_outside_domain")
        self._gravity = Signal(center,True,self._window[-1]['t'])
        if raw.t-self._gravity.source_t > cfg.sample_max_age_s:
            return result("gravity_evidence_stale")
        tilt = asin(center/cfg.gravity_mps2)
        assumption = ("independent_level_bias_calibration","constant_bias_until_expiry",
                      "qualified_standstill" if stopped else "declared_bounded_vy_dot_quasi_steady")
        bank, body_roll, bank_reason = None,None,"independent_roll_constraint_unavailable"
        p = roll_projection
        if (isinstance(p,RollProjectionEvidence) and p.binding==binding and provenance_ok(p.provenance)
                and _finite_number(p.valid_until_t) and raw.t<=p.valid_until_t
                and isinstance(p.body_roll_rad,Signal) and p.body_roll_rad.valid is True
                and _finite_number(p.body_roll_rad.value) and _finite_number(p.body_roll_rad.source_t)
                and abs(p.body_roll_rad.value)<=cfg.max_tilt_rad
                and p.body_roll_rad.source_t<=self._gravity.source_t
                and p.kind in ("documented_bank_only_sensor","independent_body_roll")):
            age_ok = (p.kind=="documented_bank_only_sensor" and p.body_roll_rad.value==0.
                      or p.kind=="independent_body_roll"
                      and raw.t-p.body_roll_rad.source_t<=cfg.sample_max_age_s)
            if age_ok:
                bank = tilt-p.body_roll_rad.value
                # A sensor that excludes roll does not measure physical roll.
                body_roll = p.body_roll_rad.value if p.kind=="independent_body_roll" else None
                bank_reason = "conditional_bank_with_"+p.kind
                assumption += (p.kind,)
        # Same ay is used in this residual. The downstream provenance explicitly
        # identifies correlated kinematic correction, never independent aiding.
        offset = cert.bias.value+self._gravity.value
        information_t = min(cert.information_t,self._gravity.source_t)
        if not stopped: information_t=min(information_t,quasi_steady.information_t)
        declaration = DeclaredLateralCorrection(raw.frame_id,sample.m3_epoch,raw.coordinate_contract,
            Signal(ay.value-offset,True,ay.source_t),
            Correction(True,offset,information_t),
            "state-b:independent-level-bias+conditional-kinematic-gravity/"+cert.calibration_id)
        return result("conditional_tilt_available",tilt,bank,body_roll,self._gravity,declaration,
                      bank_reason,assumption)


@dataclass(frozen=True)
class RoadStateResult:
    calibration: CalibrationResult
    yaw_calibration: YawCalibrationCertificate | None
    attitude: TiltResult


class CalibratedRoadStateEstimator:
    """Research part-(b) attitude extension, separate from the baseline EKF.

    Reuses unchanged M2 robust yaw initialization. The explicit held yaw
    calibration lifetime belongs ONLY to this research observer; it does not
    change M2 feedback/M3/M5 policies. No feedback from tilt to either bias.
    """
    def __init__(self, calibration_config: CalibrationConfig, yaw_initializer_config,
                 tilt_config: TiltConfig):
        self.calibration = LateralCalibrationManager(calibration_config)
        self.observer = RoadTiltObserver(tilt_config)
        self._yaw_config, self._tilt_config = yaw_initializer_config,tilt_config
        self._binding = self._yaw = self._yaw_cert = None

    def _make_yaw_initializer(self):
        return YawBiasInitializer(self._yaw_config)

    def revoke_calibration(self, reason):
        self.calibration.revoke(reason)
        self._yaw_cert = None
        self._yaw = self._make_yaw_initializer()

    def request_recalibration(self):
        self.calibration.request_recalibration()
        self._yaw_cert = None
        self._yaw = self._make_yaw_initializer()

    def update(self, sample, *, clock_id, level_evidence=None, quasi_steady=None, roll_projection=None):
        binding = SensorBinding.from_sample(sample,clock_id)
        if binding!=self._binding:
            self._binding=binding
            self._yaw = self._make_yaw_initializer()
            self._yaw_cert = None
        cal = self.calibration.update(sample,clock_id=clock_id,level_evidence=level_evidence)
        initial = self._yaw.update(sample.raw.ego,ax=sample.raw.ax,ay=sample.raw.ay)
        if (self._yaw_cert is None and initial.valid_yaw_bias and initial.accepted_t is not None
                and cal.state not in (CalibrationState.REVOKED,CalibrationState.EXPIRED,CalibrationState.SUSPECT)):
            source_t = min(initial.accepted_t,sample.raw.ego.r.source_t)
            self._yaw_cert = YawCalibrationCertificate(binding,
                f"{binding.session_id}:{binding.sensor_epoch}:yaw:{cal.version}",
                Signal(initial.bias_r,True,source_t),source_t,
                source_t+self._tilt_config.yaw_calibration_max_age_s,
                "state-b:unchanged-M2-standstill-seed:bounded-constant-gyro-bias")
        yaw_packet = None
        yc, raw = self._yaw_cert,sample.raw
        if yc and raw.ego.r and _finite_number(raw.ego.r.value):
            yaw_packet = YawCorrectionEvidence(raw.frame_id,sample.m3_epoch,raw.coordinate_contract,clock_id,
                GateInput(Signal(raw.ego.r.value-yc.bias.value,raw.ego.r.valid,raw.ego.r.source_t),
                    InputStatus.YAW_BIAS_REMOVED,Correction(True,yc.bias.value,yc.information_t)),yc)
        attitude = self.observer.update(sample,clock_id=clock_id,calibration=cal,corrected_yaw=yaw_packet,
            quasi_steady=quasi_steady,roll_projection=roll_projection)
        yaw_public = yc if (yc and raw.t<=yc.valid_until_t
            and cal.state not in (CalibrationState.REVOKED,CalibrationState.EXPIRED,CalibrationState.SUSPECT)) else None
        return RoadStateResult(cal,yaw_public,attitude)
