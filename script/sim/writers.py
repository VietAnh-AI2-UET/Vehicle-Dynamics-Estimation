"""Builds the gt, sim-truth and closed-loop tables and writes the output files.

This is the only module that writes files. Column names for ego and gt
match ``data/motion-signal-list.csv`` exactly.
"""

import csv
from math import pi
from pathlib import Path

import numpy as np

from .config import CLOSED_LOOP_TYPES, SimConfig, Vehicle
from .disturbance import Conditions
from .vehicle import State, understeer_gradient

DEG = 180 / pi
KMH = 3.6
RPM = 60 / (2 * pi)
BAR = 1e-5  # Pa → bar
HANDWHEEL_CALIBRATION_SOURCE = "m10_closed_loop_handwheel_v1:vehicle-true.csv"

_WHEEL_NAMES = {"fl": "Front left", "fr": "Front right", "rl": "Rear left", "rr": "Rear right"}

# Internal ego key → (real column name, factor from SI to the real unit). Order = signal list order.
EGO_COLUMNS: dict[str, tuple[str, float]] = {
    "v": ("Vehicle speed", KMH),
    **{f"ws_{w}": (f"{n} wheel speed", KMH) for w, n in _WHEEL_NAMES.items()},
    **{f"w_{w}": (f"{n} wheel angular speed", 1.0) for w, n in _WHEEL_NAMES.items()},
    "motor_speed": ("Front motor speed", RPM),
    "odometer": ("Odometer", 100.0),
    **{f"cnt_{w}": (f"{n} wheel rotation counter", 1.0) for w, n in _WHEEL_NAMES.items()},
    **{f"dir_{w}": (f"{n} wheel direction", 1.0) for w, n in _WHEEL_NAMES.items()},
    "standstill": ("Standstill", 1.0),
    "ax_raw": ("Longitudinal acceleration, raw", 1.0),
    "ax_filt": ("Longitudinal acceleration, filtered", 1.0),
    "ay_raw": ("Lateral acceleration, raw", 1.0),
    "ay_filt": ("Lateral acceleration, filtered", 1.0),
    "r_raw": ("Yaw rate, raw", DEG),
    "r_filt": ("Yaw rate, filtered", DEG),
    "road_slope": ("Road slope", 100.0),
    "swa": ("Steering wheel angle", DEG),
    "swa_speed": ("Steering wheel speed", DEG),
    "steer_torque": ("Steering torque", 1.0),
    "driver_steer_torque": ("Driver steering torque", 1.0),
    "steer_motor_torque": ("Steering motor torque", 1.0),
    "accel_pedal": ("Accelerator pedal position", 1.0),
    "brake_pedal": ("Brake pedal position", 1.0),
    "brake_travel": ("Brake pedal travel", 1000.0),
    "motor_torque": ("Front motor torque", 1.0),
    "friction_brake_torque": ("Friction brake torque, all wheels", 1.0),
    "master_cyl_pressure": ("Master cylinder pressure", BAR),
    **{f"bp_{w}": (f"{n} wheel brake pressure, estimated", BAR) for w, n in _WHEEL_NAMES.items()},
}

# Internal gt key → (real column name, factor from SI to the real unit). Order = signal list order.
GT_COLUMNS: dict[str, tuple[str, float]] = {
    "x": ("Ego X position", 1.0),
    "y": ("Ego Y position", 1.0),
    "speed": ("Ego speed", 1.0),
    "vx": ("Ego forward velocity", 1.0),
    "vy": ("Ego lateral velocity", 1.0),
    "vz": ("Ego vertical velocity", 1.0),
    "v_line": ("Ego lateral speed relative to the line", 1.0),
    "ax": ("Ego forward acceleration", 1.0),
    "ay": ("Ego lateral acceleration", 1.0),
    "az": ("Ego vertical acceleration", 1.0),
    "roll": ("Ego roll", DEG),
    "pitch": ("Ego pitch", DEG),
    "yaw": ("Ego yaw", DEG),
    "roll_rate": ("Ego roll rate", DEG),
    "yaw_rate": ("Ego yaw rate", DEG),
    "robot_cmd": ("Steering robot command", DEG),
    "robot_angle": ("Steering robot angle", DEG),
    "robot_speed": ("Steering robot speed", DEG),
    "robot_accel": ("Steering robot acceleration", DEG),
}


def write_all(
    out_dir: Path,
    config: SimConfig,
    vehicle: Vehicle,
    states: list[State],
    conditions: list[Conditions],
    ego: dict[str, np.ndarray],
) -> list[Path]:
    """Write ego, references and, for closed loop, driver truth and steering calibration.

    Args:
        out_dir: Output folder, e.g. ``data/sim/circle``.
        config: Scenario config (name, outputs).
        vehicle: True vehicle.
        states: True state at every step.
        conditions: Conditions at every step.
        ego: Ego signals from ``sensors.make_ego``, SI units.

    Returns:
        Paths of the written files.
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    measured, reference = split_vehicle(vehicle)
    ego_table = format_ego(ego, states)
    truth = build_sim_truth(states, conditions, vehicle)
    if config.outputs.lka_overlay:
        ego_table["Applied LKA overlay torque (Nm)"] = _array(states, "applied_lka_nm")
        truth["override_ref"] = (_array(conditions, "driver_target_offset_m") != 0).astype(float)
    files = [
        (out_dir / f"{config.name}-ego.csv", ego_table, _write_table),
        (out_dir / f"{config.name}-gt.csv", build_gt(states, conditions, config.dt), _write_table),
        (out_dir / f"{config.name}-sim-truth.csv", truth, _write_table),
        (out_dir / "vehicle-measured.csv", measured, _write_parameters),
        (out_dir / "vehicle-reference.csv", reference, _write_parameters),
    ]
    if config.scenario.type in CLOSED_LOOP_TYPES:
        files.append((out_dir / f"{config.name}-closed-loop.csv", build_closed_loop(states), _write_table))
        calibration = {name: getattr(vehicle, name) for name in ("J_sw", "B_sw", "T_fric_sw")}
        files.append((out_dir / "vehicle-handwheel.csv", calibration, _write_handwheel_calibration))
    for path, content, writer in files:
        writer(content, path)
    return [path for path, _, _ in files]


def format_ego(ego: dict[str, np.ndarray], states: list[State]) -> dict[str, np.ndarray]:
    """Renames ego signals to the real names and converts them to real units.

    Args:
        ego: Ego signals keyed by internal name, SI units.
        states: True states, used for the ``t`` column.

    Returns:
        ``t`` + 42 columns with real names and units.
    """
    table = {"t": _array(states, "t")}
    for key, (name, factor) in EGO_COLUMNS.items():
        table[name] = ego[key] * factor
    return table


def build_gt(states: list[State], conditions: list[Conditions], dt: float) -> dict[str, np.ndarray]:
    """Builds the gt table: what the reference instrument measures, no noise.

    Args:
        states: True state at every step.
        conditions: Conditions at every step (bank, grade for roll / pitch).
        dt: Step in s, for the derivative columns.

    Returns:
        ``t`` + 19 columns with real names and units.
    """
    vx, vy = _array(states, "vx"), _array(states, "vy")
    zeros = np.zeros_like(vx)
    roll = _array(conditions, "bank") + _array(states, "roll")
    robot = _array(states, "delta_sw")
    robot_speed = _gradient(robot, dt)
    signals = {
        "x": _array(states, "x"),
        "y": _array(states, "y"),
        "speed": np.hypot(vx, vy),
        "vx": vx,
        "vy": vy,
        "vz": zeros,
        "v_line": np.full_like(vx, np.nan),  # no lane in Week 1 scenarios
        "ax": _array(states, "ax"),
        "ay": _array(states, "ay"),
        "az": zeros,
        "roll": roll,
        "pitch": _array(conditions, "grade"),
        "yaw": _array(states, "yaw"),
        "roll_rate": _gradient(roll, dt),
        "yaw_rate": _array(states, "r"),
        "robot_cmd": _array(states, "delta_sw_cmd"),
        "robot_angle": robot,
        "robot_speed": robot_speed,
        "robot_accel": _gradient(robot_speed, dt),
    }
    table = {"t": _array(states, "t")}
    for key, (name, factor) in GT_COLUMNS.items():
        table[name] = signals[key] * factor
    return table


def build_sim_truth(states: list[State], conditions: list[Conditions], vehicle: Vehicle | None = None) -> dict[str, np.ndarray]:
    """Builds the sim-truth table: the answers for scoring, SI units.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.

    Returns:
        ``t`` + ``beta_ref``, ``vy_ref``, ``bank_ref``, ``grade_ref``,
        ``b_r_ref``, ``b_ax_ref``, ``b_ay_ref``, then the steering torques
        ``T_sens_ref``, ``T_EPS_ref``, ``T_aligning_ref``, ``T_driver_ref``, ``hands_on_ref``
        and optional closed-loop ``driver_grip_ref``.
    """
    vx, vy = _array(states, "vx"), _array(states, "vy")
    truth = {
        "t": _array(states, "t"),
        "beta_ref": np.arctan2(vy, np.maximum(vx, 1e-6)),
        "vy_ref": vy,
        "bank_ref": _array(conditions, "bank"),
        "grade_ref": _array(conditions, "grade"),
        "b_r_ref": _array(conditions, "b_r"),
        "b_ax_ref": _array(conditions, "b_ax"),
        "b_ay_ref": _array(conditions, "b_ay"),
        "T_sens_ref": _array(states, "T_sens"),
        "T_EPS_ref": _array(states, "T_EPS"),
        "T_aligning_ref": _array(states, "T_aligning"),
        "T_driver_ref": _array(states, "T_driver"),
        "hands_on_ref": _array(states, "hands_on"),
    }
    if any(state.driver_grip is not None for state in states):
        truth["driver_grip_ref"] = _array(states, "driver_grip")

    if vehicle is not None:
        mass = vehicle.m + _array(conditions, "m_add")
        cf_m = vehicle.Cf * _array(conditions, "Cf_scale") / mass
        cr_m = vehicle.Cr * _array(conditions, "Cr_scale") / mass
        supported = (cf_m > 0) & (cr_m > 0)
        gradient = np.full_like(cf_m, np.nan)
        gradient[supported] = (vehicle.lr / cf_m[supported] - vehicle.lf / cr_m[supported]) / (vehicle.lf + vehicle.lr)
        truth.update(Cf_m_ref=cf_m, Cr_m_ref=cr_m, K_us_ref=gradient)
    return truth


def build_closed_loop(states: list[State]) -> dict[str, np.ndarray]:
    """Builds the closed-loop result table (FR-S6), SI units.

    Args:
        states: True state at every step.

    Returns:
        ``t``, ``T_driver_model``, ``T_EPS``, ``lateral_offset``.
    """
    return {
        "t": _array(states, "t"),
        "T_driver_model": _array(states, "T_driver"),
        "T_EPS": _array(states, "T_EPS"),
        "lateral_offset": _array(states, "lateral_offset"),
    }


def split_vehicle(vehicle: Vehicle) -> tuple[dict[str, float], dict[str, float]]:
    """Cuts the true vehicle into the measured and reference parameter sets.

    Args:
        vehicle: True vehicle.

    Returns:
        ``(measured, reference)``: ``m``, ``lf``, ``lr``, ``steering_ratio``
        and ``Cf0``, ``Cr0``, ``Iz``, ``K_us``, ``steering_ratio``, ``delta_off``, ``J_c``, ``B_c``,
        ``k_tb``, ``T_fric``, ``tau_d``, ``J_sw``, ``B_sw``, ``T_fric_sw``, ``k_tbar``, ``trail_m``.
        ``steering_ratio`` is in both: measured is the estimator's input, reference is the truth
        online (a) is scored against. ``delta_off`` is 0: the simulator's steering sensor has no offset.
    """
    measured = {"m": vehicle.m, "lf": vehicle.lf, "lr": vehicle.lr, "steering_ratio": vehicle.steering_ratio}
    reference = {
        "Cf0": vehicle.Cf,
        "Cr0": vehicle.Cr,
        "Iz": vehicle.Iz,
        "K_us": understeer_gradient(vehicle),
        "steering_ratio": vehicle.steering_ratio,
        "delta_off": 0.0,
        **{name: getattr(vehicle, name) for name in (
            "J_c", "B_c", "k_tb", "T_fric", "tau_d", "J_sw", "B_sw", "T_fric_sw", "k_tbar", "trail_m")},
    }
    return measured, reference


def _write_table(table: dict[str, np.ndarray], path: Path) -> None:
    """Writes a time-series table to csv. Names with commas are quoted.

    Args:
        table: Columns keyed by name, all the same length.
        path: Output file.
    """
    columns = list(table.values())
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f, quoting=csv.QUOTE_MINIMAL)
        writer.writerow(table.keys())
        for row in zip(*columns):
            writer.writerow(_fmt(x) for x in row)


def _write_handwheel_calibration(params: dict[str, float], path: Path) -> None:
    _write_parameters(params, path, source=HANDWHEEL_CALIBRATION_SOURCE)


def _write_parameters(params: dict[str, float], path: Path, *, source: str = "simulator") -> None:
    """Writes a parameter file with columns ``parameter``, ``value``, ``source``.

    Args:
        params: Parameter name → value.
        path: Output file.
    """
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["parameter", "value", "source"])
        writer.writerows([name, _fmt(value), source] for name, value in params.items())


def _fmt(x: float) -> str:
    """Formats one value: 10 significant digits, ``NaN`` for missing.

    Args:
        x: Value.

    Returns:
        Its text in the csv.
    """
    x = float(x)
    return "NaN" if np.isnan(x) else f"{x:.10g}"


def _gradient(signal: np.ndarray, dt: float) -> np.ndarray:
    """Finite-difference derivative; zeros for a single sample.

    Args:
        signal: Signal to differentiate.
        dt: Step in s.

    Returns:
        Derivative, same length as ``signal``.
    """
    return np.gradient(signal, dt) if len(signal) > 1 else np.zeros_like(signal)


def _array(items: list, name: str) -> np.ndarray:
    """One attribute of every state or condition, as an array.

    Args:
        items: States or conditions.
        name: Attribute name.

    Returns:
        The attribute at every step.
    """
    return np.array([getattr(item, name) for item in items], dtype=float)
