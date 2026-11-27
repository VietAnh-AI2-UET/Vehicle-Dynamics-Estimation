"""MB-1 narrow adapter for Member A's simulator export at 6991eb6.

Not M12: no generic real-log health, resampling, interpolation or reference
reader. The caller opts into a versioned zero-latency simulator declaration.
Finite exported values indicate file availability only, not sensor integrity.
M12's a_x/a_y names are mapped explicitly to Member B's ax/ay names.

Use simulator_manifest(...) to declare a session and vehicle/nominal identity,
read_nominal(measured_csv, nominal_set_csv, manifest), then
read_ego(ego_csv, manifest, imported_nominal). Pass each EgoSample to the
existing M5ReplayRunner with settings.nominal = imported_nominal.parameters.
The closed-loop handwheel adapter declares its own M10 export contract.
"""

import csv
from dataclasses import dataclass
from math import isclose, isfinite, pi
from pathlib import Path

from script.log_loader.signals import SIGNALS
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.driver_torque import (
    HANDWHEEL_BALANCE, HANDWHEEL_REFERENCE, POSITIVE_DIRECTION,
    HandwheelCalibration, HandwheelFrame, TorqueDeclaration, TorqueInput,
)
from vde.state_estimator import NominalVehicleParameters

from .m3_pipeline import EgoSample


PRODUCER_REVISION = "6991eb6612974ba12613d89699cc5cfb4f06f3fa"
# CSV name, M12 name, Member B name, raw unit, SI scale, update rows.
CHANNELS = (
    ("Vehicle speed", "v", "v", "km/h", 1 / 3.6, 2),
    ("Front left wheel speed", "v_fl", "v_fl", "km/h", 1 / 3.6, 2),
    ("Front right wheel speed", "v_fr", "v_fr", "km/h", 1 / 3.6, 2),
    ("Rear left wheel speed", "v_rl", "v_rl", "km/h", 1 / 3.6, 2),
    ("Rear right wheel speed", "v_rr", "v_rr", "km/h", 1 / 3.6, 2),
    ("Standstill", "standstill", "standstill", "flag", 1., 2),
    ("Longitudinal acceleration, raw", "a_x", "ax", "m/s2", 1., 1),
    ("Lateral acceleration, raw", "a_y", "ay", "m/s2", 1., 1),
    ("Yaw rate, raw", "r", "r", "deg/s", pi / 180, 1),
    ("Steering wheel angle", "delta_sw", "delta_sw", "deg", pi / 180, 1),
)
NOMINAL_UNITS = dict(m="kg", lf="m", lr="m", steering_ratio="-", Iz="kg*m^2",
                     Cf0="N/rad (axle, both tyres)", Cr0="N/rad (axle, both tyres)",
                     K_us="rad/(m/s2)")
_HANDWHEEL_EXPORT = "m10_closed_loop_handwheel_v1:vehicle-true.csv"
# Current-row observations at 100 Hz, positive left, at the handwheel.
_HANDWHEEL_INPUTS = (
    ("Steering torque", "T_sens", "Nm", 1.),
    ("Steering wheel angle", "delta_sw", "rad", pi / 180),
    ("Steering wheel speed", "delta_sw_dot", "rad/s", pi / 180),
)
_TORQUE_DISPLAY = (("Steering torque", "T_sens"), ("Steering motor torque", "T_EPS"),
                   ("Driver steering torque", "T_driver_ecu"))
_OPTIONAL_STEERING = {entry[0] for entry in _HANDWHEEL_INPUTS} | {entry[0] for entry in _TORQUE_DISPLAY}


def simulator_manifest(*, session_id, coordinate_contract, vehicle_id, nominal_set_id,
                       sensor_epoch=0, m3_epoch=0):
    """Explicit opt-in to reviewed simulator semantics, not inferred from CSV.

    No latency metadata is exported by this producer. This declaration comes
    from its simulate/make_ego/_sample_and_hold implementation at the pinned
    revision, not from nominal signal rates or v0 metadata. Arbitrary logs and
    future producer versions need a separately reviewed contract.
    """
    return dict(schema="MEMBER_A_SIM_EXPORT_V1", producer_revision=PRODUCER_REVISION,
                session_id=session_id, sensor_epoch=sensor_epoch, m3_epoch=m3_epoch,
                coordinate_contract=coordinate_contract, vehicle_id=vehicle_id,
                nominal_set_id=nominal_set_id, period_s=.01, t_first=0.,
                axes="COG_X_FORWARD_Y_LEFT_YAW_CCW",
                speed_semantics="BODY_LONGITUDINAL_AT_COG", steering_semantics="HANDWHEEL",
                timing="ZERO_LATENCY_UPDATE_ROW_THEN_ZOH", validity="FINITE_EXPORT_ONLY",
                units={row[0]: row[3] for row in CHANNELS},
                rates_hz={row[0]: 100 // row[5] for row in CHANNELS},
                nominal_units=dict(NOMINAL_UNITS), nominal_role="OFFLINE_NOMINAL_OR_EXPLICIT_OVERRIDE")


def _validate(manifest):
    expected = simulator_manifest(session_id="check", coordinate_contract="check",
                                  vehicle_id="check", nominal_set_id="check")
    identities = ("session_id", "coordinate_contract", "vehicle_id", "nominal_set_id")
    for name in identities:
        if not isinstance(manifest.get(name), str) or not manifest[name].strip():
            raise ValueError(f"nonblank {name} required")
    for name in ("sensor_epoch", "m3_epoch"):
        if type(manifest.get(name)) is not int or manifest[name] < 0:
            raise ValueError(f"nonnegative integer {name} required")
    for name, value in expected.items():
        if name not in identities + ("sensor_epoch", "m3_epoch") and manifest.get(name) != value:
            raise ValueError(f"missing/incompatible declaration: {name}")
    # Fail on a producer/M12 catalogue change rather than silently renaming it.
    catalogue = {s.csv_name: s for s in SIGNALS if s.source == "ego"}
    for raw, m12, _, unit, _, every in CHANNELS:
        entry = catalogue.get(raw)
        if entry is None or (entry.name, entry.unit, entry.rate_hz) != (m12, unit, 100 // every):
            raise ValueError(f"Member A catalogue changed: {raw}")


def _rows(path, columns, *, optional_columns=()):
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        names = set(reader.fieldnames or ())
        if (reader.fieldnames is None or len(reader.fieldnames) != len(names)
                or not set(columns).difference(optional_columns) <= names <= set(columns)):
            raise ValueError(f"unexpected declared CSV schema: {path}")
        count = 0
        for row in reader:
            if None in row or any(value is None for value in row.values()):
                raise ValueError(f"malformed CSV row: {path}")
            count += 1
            yield row
        if not count:
            raise ValueError(f"empty CSV: {path}")


def _parameters(path, columns, allowed, *, source=None):
    values = {}
    for row in _rows(path, columns):
        name = row["parameter"]
        if name not in allowed or name in values:
            raise ValueError(f"unknown/duplicate parameter: {name}")
        if "source" in columns and not row["source"].strip():
            raise ValueError(f"parameter source missing: {name}")
        if source is not None and row["source"] != source:
            raise ValueError(f"incompatible closed-loop steering calibration source: {name}")
        try:
            value = float(row["value"])
        except ValueError:
            raise ValueError(f"invalid parameter: {name}") from None
        if not isfinite(value):
            raise ValueError(f"nonfinite parameter: {name}")
        values[name] = value
    return values


@dataclass(frozen=True)
class ImportedNominal:
    parameters: NominalVehicleParameters
    vehicle_id: str
    nominal_set_id: str


def read_nominal(measured_path, nominal_path, manifest):
    """Combine Member A's measured inputs and nominal output/explicit override.

    nominal-set.csv omits unidentifiable terms. Missing Cf0/Cr0/Iz blocks this
    import; no vehicle-reference.csv, vehicle-true.csv, fault echo or defaults
    are consulted. Units and the nominal role are caller declarations because
    the two-column nominal output does not export that metadata itself.
    """
    _validate(manifest)
    measured = _parameters(measured_path, ("parameter", "value", "source"),
                           {"m", "lf", "lr", "steering_ratio", "Iz"})
    nominal = _parameters(nominal_path, ("parameter", "value"), {"Cf0", "Cr0", "K_us", "Iz"})
    for name in ("m", "lf", "lr", "steering_ratio"):
        if name not in measured:
            raise ValueError(f"missing measured parameter: {name}")
    for name in ("Cf0", "Cr0"):
        if name not in nominal:
            raise ValueError(f"missing nominal parameter: {name}")
    inertia = measured.get("Iz", nominal.get("Iz"))
    if inertia is None:
        raise ValueError("missing nominal/measured parameter: Iz")
    if ("Iz" in measured and "Iz" in nominal
            and not isclose(measured["Iz"], nominal["Iz"], rel_tol=1e-9)):
        raise ValueError("measured/nominal Iz mismatch")
    parameters = NominalVehicleParameters(measured["m"], inertia, measured["lf"], measured["lr"],
                                           nominal["Cf0"], nominal["Cr0"], measured["steering_ratio"])
    return ImportedNominal(parameters, manifest["vehicle_id"], manifest["nominal_set_id"])


def read_ego(path, manifest, nominal):
    """Yield existing EgoSample frames with original update-row timestamps.

    Only the 43-column raw simulator ego schema is supported. The other
    columns (including NaN torque) are ignored. A changed held value is an
    error, never evidence of a new sample. NaN/empty/inf means invalid; no
    interpolation, health inference, clamping or numerical fill is performed.
    """
    for sample, _ in _read_ego_rows(path, manifest, nominal):
        yield sample


def read_simulation_ego(path, manifest, nominal):
    """Yield a state sample and its raw row, allowing absent steering inputs."""
    return _read_ego_rows(path, manifest, nominal, optional_columns=_OPTIONAL_STEERING)


def _read_ego_rows(path, manifest, nominal, *, optional_columns=()):
    _validate(manifest)
    if (not isinstance(nominal, ImportedNominal)
            or nominal.vehicle_id != manifest["vehicle_id"]
            or nominal.nominal_set_id != manifest["nominal_set_id"]):
        raise ValueError("vehicle/nominal identity mismatch")
    overlay = "Applied LKA overlay torque (Nm)"
    columns = ("t", overlay) + tuple(s.csv_name for s in SIGNALS if s.source == "ego")
    optional_columns = (*optional_columns, overlay)
    held = {}
    for cycle, row in enumerate(_rows(path, columns, optional_columns=optional_columns)):
        try:
            t = float(row["t"])
        except ValueError:
            raise ValueError("invalid source time") from None
        if not isfinite(t) or abs(t - cycle * .01) > 1e-9:
            raise ValueError("source time/grid discontinuity; no resampling")
        signals = {}
        for raw, _, name, _, scale, every in CHANNELS:
            try:
                value = float(row[raw]) if row.get(raw) else None
            except ValueError:
                if raw not in optional_columns:
                    raise ValueError(f"nonnumeric ego signal: {raw}") from None
                value = None
            if value is not None and not isfinite(value):
                value = None
            if name == "standstill" and value is not None and value not in (0., 1.):
                raise ValueError("standstill requires an explicit 0/1 flag")
            if cycle % every == 0:
                held[name] = (value, t)
            elif value != held[name][0]:
                raise ValueError(f"held value changed outside declared update row: {raw}")
            source_value, source_t = held[name]
            converted = (None if source_value is None else bool(source_value)) if name == "standstill" else (
                None if source_value is None else source_value * scale)
            signals[name] = Signal(converted, source_value is not None, source_t)
        identity = FrameId(manifest["session_id"], manifest["sensor_epoch"], cycle)
        gate = GateSample(t, signals["standstill"], signals["v"], signals["r"],
                          tuple(signals[f"v_{w}"] for w in ("fl", "fr", "rl", "rr")))
        raw_frame = M2InputFrame(identity, t, manifest["coordinate_contract"], gate, signals["ax"], signals["ay"])
        yield EgoSample(raw_frame, signals["delta_sw"], manifest["m3_epoch"]), row


def read_handwheel_calibration(path):
    """The closed-loop export supplies SI parameters above the torsion bar."""
    keys = ("J_sw", "B_sw", "T_fric_sw")
    values = _parameters(path, ("parameter", "value", "source"), keys, source=_HANDWHEEL_EXPORT)
    if any(key not in values for key in keys):
        raise ValueError("closed-loop steering calibration requires J_sw, B_sw and T_fric_sw")
    catalogue = {s.csv_name: s for s in SIGNALS if s.source == "ego"}
    for raw, name, unit, _ in _HANDWHEEL_INPUTS:
        entry = catalogue.get(raw)
        raw_unit = {"rad": "deg", "rad/s": "deg/s"}.get(unit, unit)
        if entry is None or (entry.name, entry.unit, entry.rate_hz) != (name, raw_unit, 100):
            raise ValueError(f"incompatible M10 steering catalogue: {raw}")
    return HandwheelCalibration(*(values[key] for key in keys), source=_HANDWHEEL_EXPORT)


def _steering_number(row, name):
    raw = row.get(name)
    if raw is None or not raw.strip():
        return None
    try:
        return float(raw)
    except ValueError:
        return float("nan")


def handwheel_frame(row, t, clock_id):
    """Map a declared closed-loop export row to its original-time M9 inputs."""
    inputs = []
    for raw, _, unit, scale in _HANDWHEEL_INPUTS:
        value = _steering_number(row, raw)
        declaration = TorqueDeclaration(unit, POSITIVE_DIRECTION, HANDWHEEL_REFERENCE,
                                        HANDWHEEL_BALANCE, clock_id, _HANDWHEEL_EXPORT)
        signal = Signal(value * scale, True, t) if value is not None else None
        inputs.append(TorqueInput(signal, declaration, t))
    return HandwheelFrame(t, clock_id, *inputs)


def torque_display(row):
    """Raw ego torque observations for display, including the held ECU baseline."""
    return {key: _steering_number(row, raw) for raw, key in _TORQUE_DISPLAY} | {
        "T_LKA": _steering_number(row, "Applied LKA overlay torque (Nm)")}
