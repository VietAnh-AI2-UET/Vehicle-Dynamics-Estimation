"""Offline replay of explicitly normalized ego data; NOT an M12 preprocessor.

No conversion, interpolation, source-time inference or truth access occurs in
the reader or runner. References belong exclusively to the separate scorer.
All settings and signal provenance must be declared by the supplying module.
"""

import csv
from dataclasses import asdict, dataclass
from math import isfinite
from time import perf_counter_ns

from vde.bias_feedback import (
    AxisLifecyclePolicy, BiasFeedbackIntegrator, FeedbackLifecyclePolicy,
    FeedbackDecision, FeedbackPolicy, FrameId, M2CorrectionFrame, M2InputFrame,
)
from vde.bias_removal import GateSample, Signal, StandstillGateConfig, WheelProfile, YawBiasConfig
from vde.state_estimator import EKFConfig, EKFInput, EKFResult, ModelAssumptions, NominalVehicleParameters, VehicleStateEKF


SIGNAL_UNITS = dict(standstill="flag", v="m/s", r="rad/s", ax="m/s2", ay="m/s2",
                    delta_sw="rad", v_fl="m/s", v_fr="m/s", v_rl="m/s", v_rr="m/s")
IDENTITY_COLUMNS = ("session_id", "sensor_epoch", "m3_epoch", "cycle_id", "t")
EGO_COLUMNS = IDENTITY_COLUMNS + tuple(
    column for name in SIGNAL_UNITS for column in (name, name+"_valid", name+"_source_t"))
REFERENCE_COLUMNS = IDENTITY_COLUMNS + ("vy_mps", "beta_rad", "yaw_bias_radps")


@dataclass(frozen=True)
class EgoSample:
    raw: M2InputFrame
    steering_wheel_angle: Signal
    m3_epoch: int


@dataclass(frozen=True)
class PipelineSettings:
    nominal: NominalVehicleParameters
    ekf: EKFConfig
    assumptions: ModelAssumptions
    initializer: YawBiasConfig
    feedback: FeedbackPolicy
    lifecycle: FeedbackLifecyclePolicy
    start_mode: str

    def __post_init__(self):
        if self.start_mode not in ("wait_for_seed", "immediate"):
            raise ValueError("explicit wait_for_seed or immediate start mode required")
        if (self.ekf.coordinate_contract != self.feedback.coordinate_contract
                or self.ekf.period_s != self.feedback.cycle_period_s
                or self.ekf.period_s != .01):
            raise ValueError("matching 100 Hz coordinate and cycle contracts required")

    def as_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, data):
        initial = dict(data["initializer"])
        gate = dict(initial["gate"])
        gate["wheel_profile"] = WheelProfile(gate["wheel_profile"])
        initial["gate"] = StandstillGateConfig(**gate)
        life = dict(data["lifecycle"])
        for axis in ("r", "ax", "ay"):
            life[axis] = AxisLifecyclePolicy(**life[axis])
        return cls(NominalVehicleParameters(**data["nominal"]), EKFConfig(**data["ekf"]),
                   ModelAssumptions(**data["assumptions"]), YawBiasConfig(**initial),
                   FeedbackPolicy(**data["feedback"]), FeedbackLifecyclePolicy(**life), data["start_mode"])


def validate_manifest(manifest, coordinate_contract):
    expected = dict(schema="VDE_NORMALIZED_EGO_V1", coordinate_contract=coordinate_contract,
                    processing_period_s=.01, axes="COG_X_FORWARD_Y_LEFT_YAW_CCW",
                    speed_semantics="BODY_LONGITUDINAL_AT_COG", steering_semantics="HANDWHEEL")
    for name, value in expected.items():
        if manifest.get(name) != value:
            raise ValueError(f"missing/incompatible manifest {name}")
    if manifest.get("units") != SIGNAL_UNITS:
        raise ValueError("explicit normalized SI units required for every channel")
    provenance = manifest.get("provenance", {})
    for name in SIGNAL_UNITS:
        entry = provenance.get(name, {})
        column = entry.get("column")
        if entry.get("role") == "unavailable" and column is None:
            continue
        if (entry.get("role") != "production_ego" or not isinstance(column, str) or not column
                or any(token in column.lower() for token in ("true", "gt_", "gt:", "reference", "ideal"))):
            raise ValueError(f"explicit non-reference ego provenance required: {name}")


def _bool(value):
    if value not in ("true", "false"):
        raise ValueError("CSV booleans must be true/false; no inferred validity")
    return value == "true"


def _optional_float(value):
    return None if value == "" else float(value)


def _identity(row):
    return (row["session_id"], int(row["sensor_epoch"]), int(row["m3_epoch"]), int(row["cycle_id"]))


def _rows(path, columns):
    with open(path, newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or len(reader.fieldnames) != len(columns) or set(reader.fieldnames) != set(columns):
            raise ValueError("exact declared columns required; ego/reference schemas must stay separate")
        for row in reader:
            if None in row or any(v is None for v in row.values()):
                raise ValueError("malformed CSV row")
            yield row


def read_normalized_ego(path, manifest, settings):
    """Streaming schema adapter; missing values remain missing, never filled."""
    validate_manifest(manifest, settings.ekf.coordinate_contract)
    for row in _rows(path, EGO_COLUMNS):
        session, sensor, m3, cycle = _identity(row)
        fid = FrameId(session, sensor, cycle)
        t = float(row["t"])
        if not isfinite(t) or m3 < 0:
            raise ValueError("finite time and nonnegative M3 epoch required")
        signals = {}
        for name in SIGNAL_UNITS:
            if manifest["provenance"][name]["role"] == "unavailable" and (
                    row[name] != "" or row[name+"_valid"] != "false" or row[name+"_source_t"] != ""):
                raise ValueError(f"unavailable channel must remain missing/invalid: {name}")
            value = row[name]
            value = (None if value == "" else _bool(value)) if name == "standstill" else _optional_float(value)
            signals[name] = Signal(value, _bool(row[name+"_valid"]), _optional_float(row[name+"_source_t"]))
        ego = GateSample(t, signals["standstill"], signals["v"], signals["r"],
                         tuple(signals[name] for name in ("v_fl", "v_fr", "v_rl", "v_rr")))
        raw = M2InputFrame(fid, t, settings.ekf.coordinate_contract, ego, signals["ax"], signals["ay"])
        yield EgoSample(raw, signals["delta_sw"], m3)


@dataclass(frozen=True)
class ReferenceSample:
    """Validation-only values; never a PipelineRunner argument."""
    t: float
    vy_mps: float | None
    beta_rad: float | None
    yaw_bias_radps: float | None


def read_references(path):
    references = {}
    for row in _rows(path, REFERENCE_COLUMNS):
        key = _identity(row)
        values = [float(row["t"])] + [_optional_float(row[name]) for name in REFERENCE_COLUMNS[-3:]]
        if key in references or any(v is not None and not isfinite(v) for v in values):
            raise ValueError("duplicate/nonfinite offline reference")
        references[key] = ReferenceSample(*values)
    return references


@dataclass(frozen=True)
class PipelineOutcome:
    correction: M2CorrectionFrame
    estimate: EKFResult | None
    decision: FeedbackDecision | None
    seed_consumed: bool
    reset: str | None
    elapsed_ms: float


class PipelineRunner:
    """Serial M2 -> M3 -> stage F[k] -> next-cycle C[k+1]. No scoring access."""

    def __init__(self, settings):
        self.settings = settings
        self.m2 = self.m3 = None
        self._identity = None

    def step(self, sample: EgoSample, *, deliver_feedback=True):
        start = perf_counter_ns()
        raw, settings = sample.raw, self.settings
        identity = (raw.frame_id.session_id, raw.frame_id.sensor_epoch, sample.m3_epoch)
        reset = None
        if self._identity is None or identity[:2] != self._identity[:2]:
            if (self._identity is not None and identity[0] == self._identity[0]
                    and identity[1] <= self._identity[1]):
                raise ValueError("sensor epoch must advance within a session")
            if raw.frame_id.cycle_id != 0:
                raise ValueError("global session/epoch must begin at cycle zero")
            self.m2 = BiasFeedbackIntegrator(settings.initializer, settings.feedback,
                                             session_id=identity[0], sensor_epoch=identity[1],
                                             m3_epoch=identity[2], lifecycle=settings.lifecycle)
            self.m3 = None
            reset = "global"
        elif identity[2] != self._identity[2]:
            self.m2.reset_m3(m3_epoch=identity[2])
            self.m3 = None
            reset = "m3_only"
        self._identity = identity
        corrected = self.m2.process(raw)
        consumed = False
        if self.m3 is None:
            seed = self.m2.offer_seed() if settings.start_mode == "wait_for_seed" else None
            if seed is not None or settings.start_mode == "immediate":
                candidate = VehicleStateEKF(settings.nominal, settings.ekf, settings.assumptions,
                                             session_id=identity[0], sensor_epoch=identity[1],
                                             m3_epoch=identity[2], seed=seed)
                if seed is not None:
                    self.m2.acknowledge_seed(seed.seed_id)
                    consumed = True
                self.m3 = candidate
        estimate = decision = None
        if self.m3 is not None:
            m3_input = self.m2.prepare_m3_input()
            estimate = self.m3.update(EKFInput(m3_input, raw.ego.v, sample.steering_wheel_angle))
            if deliver_feedback:
                decision = self.m2.stage_feedback(estimate.feedback)
        return PipelineOutcome(corrected, estimate, decision, consumed, reset,
                               (perf_counter_ns()-start)/1e6)

    def retained_counts(self):
        """Read-only instrumentation of retained structures, not heap bytes."""
        initial = self.m2._initializer
        result = dict(frame_history=len(self.m2._history), pending_axes=len(self.m2._pending),
                      active_axes=len(self.m2._active), candidate_samples=len(initial._window))
        if self.m3 is not None:
            result.update(control_entries=len(self.m3._controls),
                          numeric_state_bytes=self.m3._x.nbytes+self.m3._p.nbytes)
        return result
