"""Research calibration lifecycle, separated from later road tilt estimation.

The level-pad assertion is independent acquisition evidence, not something
inferred from ay, a scenario name, or a reference. False level assertions
remain unidentifiable. A certificate assumes bias stability only until its
declared expiry. No estimator or road residual can renew that certificate.
"""
from collections import deque
from dataclasses import dataclass
from enum import Enum
from statistics import median

from .bias_feedback import FrameId
from .bias_removal import Signal, StandstillGate, StandstillGateConfig, _finite_number


@dataclass(frozen=True)
class SensorBinding:
    session_id: str
    sensor_epoch: int
    coordinate_contract: str
    clock_id: str

    def __post_init__(self):
        if (any(not isinstance(v, str) or not v.strip() for v in
                (self.session_id, self.coordinate_contract, self.clock_id))
                or type(self.sensor_epoch) is not int or self.sensor_epoch < 0):
            raise ValueError("explicit physical sensor/coordinate/clock binding required")

    @classmethod
    def from_sample(cls, sample, clock_id):
        return cls(sample.raw.frame_id.session_id, sample.raw.frame_id.sensor_epoch,
                   sample.raw.coordinate_contract, clock_id)


def provenance_ok(value):
    return (isinstance(value, str) and bool(value.strip())
            and not any(t in value.lower() for t in ("truth", "reference", "gt:")))


@dataclass(frozen=True)
class LevelPadEvidence:
    binding: SensorBinding
    evidence_id: str
    information_t: float
    valid_from_t: float
    valid_until_t: float  # Only this short acquisition interval is level.
    bias_valid_until_t: float  # Independent bounded bias-stability assumption.
    level_confirmed: bool
    provenance: str

    def supports(self, binding, source_t, now):
        times = (self.information_t, self.valid_from_t, self.valid_until_t, self.bias_valid_until_t)
        return (self.binding == binding and self.level_confirmed is True
                and provenance_ok(self.provenance) and isinstance(self.evidence_id, str)
                and bool(self.evidence_id.strip()) and all(_finite_number(t) for t in times)
                and self.information_t <= self.valid_from_t <= source_t <= now <= self.valid_until_t
                and now <= self.bias_valid_until_t)


class CalibrationState(str, Enum):
    UNINITIALIZED = "uninitialized"
    COLLECTING = "collecting"
    READY = "ready"
    EXPIRED = "expired"
    REVOKED = "revoked"
    SUSPECT = "suspect"


@dataclass(frozen=True)
class CalibrationConfig:
    standstill: StandstillGateConfig
    window_samples: int = 101
    min_span_s: float = 1.
    max_mad_scale_mps2: float = .1
    min_inlier_fraction: float = .9
    inlier_floor_mps2: float = .15
    max_abs_bias_mps2: float = 1.
    sample_max_age_s: float = .03
    max_age_s: float = 120.
    health_samples: int = 21
    disagreement_mps2: float = .15

    def __post_init__(self):
        if not isinstance(self.standstill, StandstillGateConfig):
            raise ValueError("validated standstill configuration required")
        for name, v in vars(self).items():
            if name == "standstill":
                continue
            if name in ("window_samples", "health_samples"):
                if type(v) is not int or v < 3:
                    raise ValueError("at least 3 distinct samples required")
            elif not _finite_number(v) or v <= 0:
                raise ValueError("finite positive calibration settings required")
        if self.min_inlier_fraction > 1:
            raise ValueError("inlier fraction <= 1 required")


@dataclass(frozen=True)
class LateralCalibrationCertificate:
    binding: SensorBinding
    calibration_id: str
    version: int
    bias: Signal
    first_frame: FrameId
    last_frame: FrameId
    support_start_t: float
    support_end_t: float
    issued_t: float
    information_t: float  # min(level assertion time, original bias evidence time)
    valid_until_t: float
    level_evidence_id: str
    level_information_t: float
    sample_count: int
    mad_scale_mps2: float
    provenance: str


@dataclass(frozen=True)
class CalibrationResult:
    certificate: LateralCalibrationCertificate | None
    state: CalibrationState
    reason: str
    standstill_qualified: bool
    version: int
    frame_id: FrameId
    t: float
    m3_epoch: int


class LateralCalibrationManager:
    def __init__(self, config: CalibrationConfig):
        self.config = config
        self._binding = self._frame = None
        self._version = 0
        self._failed = False
        self._restart()

    def _restart(self):
        self._gate = StandstillGate(self.config.standstill)
        self._window = deque(maxlen=self.config.window_samples)
        self._health = deque(maxlen=self.config.health_samples)
        self._last_ay = self._level_id = self._certificate = None
        self._state = CalibrationState.UNINITIALIZED
        self._reason = "level_calibration_unavailable"

    def request_recalibration(self):
        """Explicit new acquisition; never revive or renew an old certificate."""
        self._version += 1
        self._restart()

    def revoke(self, reason):
        if not isinstance(reason, str) or not reason.strip():
            raise ValueError("explicit revocation reason required")
        self._certificate = None
        self._window.clear()
        self._health.clear()
        self._state, self._reason = CalibrationState.REVOKED, reason

    def update(self, sample, *, clock_id, level_evidence=None):
        raw, cfg = sample.raw, self.config
        binding = SensorBinding.from_sample(sample, clock_id)
        stamp = (raw.frame_id.cycle_id, raw.t)

        def result(qualified=False):
            return CalibrationResult(self._certificate if self._state is CalibrationState.READY else None,
                                     self._state, self._reason, qualified, self._version,
                                     raw.frame_id,raw.t,sample.m3_epoch)

        if binding != self._binding:
            previous = self._binding
            self._restart()
            self._version += 1
            self._binding, self._frame = binding, None
            self._failed = raw.frame_id.cycle_id != 0
            if (previous is not None and binding.session_id == previous.session_id
                    and (binding.sensor_epoch <= previous.sensor_epoch)):
                self._failed = True  # Clock/coordinates cannot change silently.
        if (self._failed or not _finite_number(raw.t) or raw.ego.t != raw.t
                or type(sample.m3_epoch) is not int or sample.m3_epoch < 0
                or self._frame is not None and (stamp[0] != self._frame[0]+1
                    or abs(stamp[1]-self._frame[1]-.01) > 1e-9)):
            self._failed = True
            self.revoke("protocol_reset_required")
            return result()
        self._frame = stamp
        gate = self._gate.update(raw.ego)
        if self._state in (CalibrationState.EXPIRED, CalibrationState.REVOKED, CalibrationState.SUSPECT):
            return result(gate.qualified)
        if self._certificate and raw.t > self._certificate.valid_until_t:
            self._certificate = None
            self._state, self._reason = CalibrationState.EXPIRED, "calibration_expired"
            return result(gate.qualified)
        ay = raw.ay
        if (not isinstance(ay, Signal) or ay.valid is not True or not _finite_number(ay.value)
                or not _finite_number(ay.source_t) or not 0 <= raw.t-ay.source_t <= cfg.sample_max_age_s):
            self._window.clear()
            self._health.clear()
            if self._certificate is None:
                self._reason = "calibration_ay_unavailable"
            return result(gate.qualified)
        if self._last_ay is not None and (ay.source_t < self._last_ay.source_t
                or ay.source_t == self._last_ay.source_t and ay.value != self._last_ay.value):
            self._failed = True
            self.revoke("ay_source_discontinuity")
            return result()
        fresh = self._last_ay is None or ay.source_t > self._last_ay.source_t
        self._last_ay = ay
        level = (isinstance(level_evidence, LevelPadEvidence)
                 and level_evidence.supports(binding, ay.source_t, raw.t))
        if self._certificate is not None:
            # Only independently confirmed level data can challenge bias.
            # A bank residual NEVER adapts this certificate.
            if level and gate.qualified and fresh:
                self._health.append(ay.value-self._certificate.bias.value)
                if (len(self._health) == cfg.health_samples
                        and abs(median(self._health)) > cfg.disagreement_mps2):
                    self._certificate = None
                    self._state, self._reason = CalibrationState.SUSPECT, "level_recheck_disagrees"
            else:
                self._health.clear()
            return result(gate.qualified)
        if not level or not gate.qualified:
            self._window.clear()
            self._state = CalibrationState.UNINITIALIZED
            self._reason = "level_evidence_unavailable" if not level else "standstill_"+gate.reason.value
            return result(gate.qualified)
        if self._level_id != level_evidence:
            self._window.clear()
            self._level_id = level_evidence
        if fresh:
            self._window.append((raw.frame_id, ay))
        self._state, self._reason = CalibrationState.COLLECTING, "calibration_sample_count_or_span"
        if (len(self._window) < cfg.window_samples
                or self._window[-1][1].source_t-self._window[0][1].source_t < cfg.min_span_s-1e-9):
            return result(True)
        values = [s.value for _,s in self._window]
        location = median(values)
        scale = 1.4826*median(abs(v-location) for v in values)
        bound = max(cfg.inlier_floor_mps2, 3*scale)
        if (scale > cfg.max_mad_scale_mps2 or abs(location) > cfg.max_abs_bias_mps2
                or sum(abs(v-location) <= bound for v in values)/len(values) < cfg.min_inlier_fraction):
            self._reason = "calibration_quality_rejected"
            return result(True)
        first, last = self._window[0], self._window[-1]
        self._certificate = LateralCalibrationCertificate(binding,
            f"{binding.session_id}:{binding.sensor_epoch}:ay:{self._version}", self._version,
            Signal(location, True, last[1].source_t), first[0], last[0], first[1].source_t, last[1].source_t,
            raw.t, min(last[1].source_t, level_evidence.information_t),
            min(last[1].source_t+cfg.max_age_s, level_evidence.bias_valid_until_t),
            level_evidence.evidence_id, level_evidence.information_t, len(values), scale,
            "state-b:independent-level-calibration/"+level_evidence.provenance)
        self._state, self._reason = CalibrationState.READY, "calibration_ready_conditional_constant_bias"
        self._health.clear()
        return result(True)
