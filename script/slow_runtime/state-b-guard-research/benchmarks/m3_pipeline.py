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


from vde.state_pipeline import EgoSample, PipelineSettings, PipelineOutcome, PipelineRunner


SIGNAL_UNITS = dict(standstill="flag", v="m/s", r="rad/s", ax="m/s2", ay="m/s2",
                    delta_sw="rad", v_fl="m/s", v_fr="m/s", v_rl="m/s", v_rr="m/s")
IDENTITY_COLUMNS = ("session_id", "sensor_epoch", "m3_epoch", "cycle_id", "t")
EGO_COLUMNS = IDENTITY_COLUMNS + tuple(
    column for name in SIGNAL_UNITS for column in (name, name+"_valid", name+"_source_t"))
REFERENCE_COLUMNS = IDENTITY_COLUMNS + ("vy_mps", "beta_rad", "yaw_bias_radps")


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
