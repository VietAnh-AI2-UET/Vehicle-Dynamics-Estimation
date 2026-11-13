"""The signal table: CSV name → code name, unit, rate. Copied from docs/signal-mapping.md section 2.

Data only, no logic. When the doc changes, change this file.
"""

from typing import NamedTuple

import numpy as np


class Signal(NamedTuple):
    """One raw CSV signal.

    Attributes:
        source: ``"ego"`` or ``"gt"``.
        csv_name: Column name in the raw CSV.
        name: Code column name after loading.
        unit: Unit in the raw CSV.
        rate_hz: Real sample rate in Hz.
    """

    source: str
    csv_name: str
    name: str
    unit: str
    rate_hz: int


SIGNALS: list[Signal] = [
    Signal("ego", "Vehicle speed", "v", "km/h", 50),
    Signal("ego", "Front left wheel speed", "v_fl", "km/h", 50),
    Signal("ego", "Front right wheel speed", "v_fr", "km/h", 50),
    Signal("ego", "Rear left wheel speed", "v_rl", "km/h", 50),
    Signal("ego", "Rear right wheel speed", "v_rr", "km/h", 50),
    Signal("ego", "Front left wheel angular speed", "w_fl", "rad/s", 50),
    Signal("ego", "Front right wheel angular speed", "w_fr", "rad/s", 50),
    Signal("ego", "Rear left wheel angular speed", "w_rl", "rad/s", 50),
    Signal("ego", "Rear right wheel angular speed", "w_rr", "rad/s", 50),
    Signal("ego", "Front motor speed", "w_m", "rpm", 100),
    Signal("ego", "Odometer", "odo", "cm", 50),
    Signal("ego", "Front left wheel rotation counter", "n_fl", "count", 50),
    Signal("ego", "Front right wheel rotation counter", "n_fr", "count", 50),
    Signal("ego", "Rear left wheel rotation counter", "n_rl", "count", 50),
    Signal("ego", "Rear right wheel rotation counter", "n_rr", "count", 50),
    Signal("ego", "Front left wheel direction", "dir_fl", "state", 50),
    Signal("ego", "Front right wheel direction", "dir_fr", "state", 50),
    Signal("ego", "Rear left wheel direction", "dir_rl", "state", 50),
    Signal("ego", "Rear right wheel direction", "dir_rr", "state", 50),
    Signal("ego", "Standstill", "standstill", "flag", 50),
    Signal("ego", "Longitudinal acceleration, raw", "a_x", "m/s2", 100),
    Signal("ego", "Longitudinal acceleration, filtered", "a_x_filt", "m/s2", 100),
    Signal("ego", "Lateral acceleration, raw", "a_y", "m/s2", 100),
    Signal("ego", "Lateral acceleration, filtered", "a_y_filt", "m/s2", 100),
    Signal("ego", "Yaw rate, raw", "r", "deg/s", 100),
    Signal("ego", "Yaw rate, filtered", "r_filt", "deg/s", 100),
    Signal("ego", "Road slope", "theta_ecu", "%", 50),
    Signal("ego", "Steering wheel angle", "delta_sw", "deg", 100),
    Signal("ego", "Steering wheel speed", "delta_sw_dot", "deg/s", 100),
    Signal("ego", "Steering torque", "T_sens", "Nm", 100),
    Signal("ego", "Driver steering torque", "T_driver_ecu", "Nm", 50),
    Signal("ego", "Steering motor torque", "T_EPS", "Nm", 50),
    Signal("ego", "Accelerator pedal position", "pedal_acc", "%", 100),
    Signal("ego", "Brake pedal position", "pedal_brk", "%", 50),
    Signal("ego", "Brake pedal travel", "pedal_brk_travel", "mm", 50),
    Signal("ego", "Front motor torque", "T_m", "Nm", 100),
    Signal("ego", "Friction brake torque, all wheels", "T_brk", "Nm", 25),
    Signal("ego", "Master cylinder pressure", "p_mc", "bar", 50),
    Signal("ego", "Front left wheel brake pressure, estimated", "p_fl", "bar", 50),
    Signal("ego", "Front right wheel brake pressure, estimated", "p_fr", "bar", 50),
    Signal("ego", "Rear left wheel brake pressure, estimated", "p_rl", "bar", 50),
    Signal("ego", "Rear right wheel brake pressure, estimated", "p_rr", "bar", 50),
    Signal("gt", "Ego X position", "gt_x", "m", 100),
    Signal("gt", "Ego Y position", "gt_y", "m", 100),
    Signal("gt", "Ego speed", "gt_v", "m/s", 100),
    Signal("gt", "Ego forward velocity", "gt_vx", "m/s", 100),
    Signal("gt", "Ego lateral velocity", "gt_vy", "m/s", 100),
    Signal("gt", "Ego vertical velocity", "gt_vz", "m/s", 100),
    Signal("gt", "Ego lateral speed relative to the line", "gt_vy_line", "m/s", 100),
    Signal("gt", "Ego forward acceleration", "gt_ax", "m/s2", 100),
    Signal("gt", "Ego lateral acceleration", "gt_ay", "m/s2", 100),
    Signal("gt", "Ego vertical acceleration", "gt_az", "m/s2", 100),
    Signal("gt", "Ego roll", "gt_roll", "deg", 100),
    Signal("gt", "Ego pitch", "gt_pitch", "deg", 100),
    Signal("gt", "Ego yaw", "gt_yaw", "deg", 100),
    Signal("gt", "Ego roll rate", "gt_roll_rate", "deg/s", 100),
    Signal("gt", "Ego yaw rate", "gt_yaw_rate", "deg/s", 100),
    Signal("gt", "Steering robot command", "gt_robot_cmd", "deg", 100),
    Signal("gt", "Steering robot angle", "gt_robot_angle", "deg", 100),
    Signal("gt", "Steering robot speed", "gt_robot_speed", "deg/s", 100),
    Signal("gt", "Steering robot acceleration", "gt_robot_accel", "deg/s2", 100),
]

# In the signal list but unused by (a)–(e). Dropped on load.
OUT_OF_SCOPE: set[str] = {
    "Target X position", "Target Y position", "Target speed", "Target acceleration",
    "Target yaw", "Target yaw rate", "Longitudinal distance to target", "Lateral distance to target",
    "Longitudinal speed relative to target", "Lateral speed relative to target", "Time to collision",
}

# Not in the signal list. Kept as ego columns, already SI, when a log has them.
OPTIONAL_EGO: set[str] = {"c0", "c1", "T_req"}

# Multiply by this to get SI. Units not listed are already SI.
DEG = np.pi / 180
SCALE_TO_SI: dict[str, float] = {
    "km/h": 1 / 3.6, "deg": DEG, "deg/s": DEG, "deg/s2": DEG, "rpm": 2 * np.pi / 60, "cm": 0.01,
}

# Road slope is in %, converted with atan(x / 100), not a scale.
PERCENT_ANGLE: set[str] = {"theta_ecu"}

# Resampled by holding the last value, never interpolated.
HOLD_UNITS: set[str] = {"flag", "state", "count"}

# Unwrapped before interpolation, so 359° → 1° is not a jump.
UNWRAP: set[str] = {"gt_yaw"}

# ego columns each feature needs (cleaned names). A missing one stops the run.
REQUIRED_EGO: dict[str, set[str]] = {
    "a": {"delta_sw", "a_y", "r", "v"},
    "b": {"delta_sw", "a_x", "a_y", "r", "v"},
    "c": {"delta_sw", "a_x", "a_y", "r", "v"},
    "d": {"delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "v"},
    "e": {"delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "a_x", "a_y", "r", "v"},
}

BY_CSV_NAME: dict[str, Signal] = {s.csv_name: s for s in SIGNALS}
BY_NAME: dict[str, Signal] = {s.name: s for s in SIGNALS}
