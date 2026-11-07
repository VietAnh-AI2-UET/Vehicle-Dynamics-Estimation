"""M12 Log Loader: turn a test-vehicle log into estimator input and scoring data.

Steps: rename CSV signals to internal names, convert to SI, resample to 100 Hz,
split ego from gt, derive the `_ref` columns from gt. Estimators receive
`Log.ego` only. The signal table and the rules are documented in
docs/signal-mapping.md, and tests keep the two in sync.

Assumed file format, until a real log arrives: one wide CSV, a time column `t`
in seconds, one column per signal named as in docs/motion-signal-list.csv, with
an optional `ego: ` or `gt: ` prefix. Slower signals may be empty between samples.
"""

from dataclasses import dataclass, field
from enum import Enum
from pathlib import Path
from typing import NamedTuple

import numpy as np
import pandas as pd

DT_S = 0.01
# Slowest signal is 25 Hz (40 ms). A longer hole is a dropout, so it stays NaN.
MAX_GAP_S = 0.2
# Below this speed, vy / vx is noise.
MIN_VX_FOR_BETA_MPS = 1.0

DEG = np.pi / 180


class Signal(NamedTuple):
    source: str
    csv_name: str
    name: str
    unit: str
    rate_hz: int


SIGNALS = [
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

# In the signal list, but out of scope for (a)-(e). Dropped on load.
OUT_OF_SCOPE = {
    "Target X position",
    "Target Y position",
    "Target speed",
    "Target acceleration",
    "Target yaw",
    "Target yaw rate",
    "Longitudinal distance to target",
    "Lateral distance to target",
    "Longitudinal speed relative to target",
    "Lateral speed relative to target",
    "Time to collision",
}

# Not in the current signal list. Kept as ego columns when a log has them.
OPTIONAL_EGO = {"c0", "c1", "T_req"}

SCALE_TO_SI = {"km/h": 1 / 3.6, "deg": DEG, "deg/s": DEG, "deg/s2": DEG, "rpm": 2 * np.pi / 60, "cm": 0.01}
# These hold a value until the next sample. Averaging them gives states that never existed.
HOLD_UNITS = {"flag", "state", "count"}

_BY_CSV_NAME = {s.csv_name: s for s in SIGNALS}


class Tier(Enum):
    REFERENCE = "Reference"
    APPROXIMATE = "Approximate reference"
    NONE = "No reference"


# Every column of `Log.refs`, with what scoring may claim for it.
REF_TIERS = {
    "vy_ref": Tier.REFERENCE,
    "beta_ref": Tier.REFERENCE,
    "r_ref": Tier.REFERENCE,
    "b_r_ref": Tier.REFERENCE,
    "bank_ref": Tier.APPROXIMATE,
    "grade_ref": Tier.APPROXIMATE,
    "ax_ref": Tier.APPROXIMATE,
    "ay_ref": Tier.APPROXIMATE,
    "b_ax_ref": Tier.APPROXIMATE,
    "b_ay_ref": Tier.APPROXIMATE,
}

_BIAS_REFS = [("b_r_ref", "r", "r_ref"), ("b_ax_ref", "a_x", "ax_ref"), ("b_ay_ref", "a_y", "ay_ref")]

REQUIRED_EGO = {
    "a": {"delta_sw", "a_y", "r", "v"},
    "b": {"delta_sw", "a_x", "a_y", "r", "v"},
    "c": {"delta_sw", "a_x", "a_y", "r", "v"},
    "d": {"delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "v"},
    "e": {"delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "a_y", "v"},
}

NOTICE_NO_CAMERA = "Camera-corrected observer disabled: c0, c1 are not in this log."
NOTICE_NO_T_REQ = (
    "Identified from Steering motor torque to Steering wheel angle: T_req is not in this log, "
    "so controller-interface latency cannot be identified."
)


@dataclass
class Log:
    """One log on the 100 Hz grid, in SI. All frames share the index `t` (s)."""

    ego: pd.DataFrame
    gt: pd.DataFrame
    refs: pd.DataFrame
    baselines: pd.DataFrame
    unknown_columns: list = field(default_factory=list)
    ref_tiers: dict = field(default_factory=lambda: dict(REF_TIERS))

    def missing_columns(self, feature):
        """Required ego columns this log lacks for a feature. Non-empty blocks the run."""
        return sorted(REQUIRED_EGO[feature] - set(self.ego.columns))

    def notices(self, feature):
        """Reduced-capability messages to show for a feature instead of failing."""
        if feature == "b" and not {"c0", "c1"} <= set(self.ego.columns):
            return [NOTICE_NO_CAMERA]
        if feature == "d" and "T_req" not in self.ego.columns:
            return [NOTICE_NO_T_REQ]
        return []


def load_log(path_or_frame, truth=None):
    """Read a raw log and return it as a `Log`.

    `truth` is an optional simulator truth file or frame: `t` plus `_ref` columns in SI.
    A truth column replaces the one derived from gt and has the Reference tier.
    """
    raw = pd.read_csv(path_or_frame) if isinstance(path_or_frame, (str, Path)) else path_or_frame
    raw = raw.rename(columns=_strip_source_prefix)
    if "t" not in raw.columns:
        raise ValueError("Log has no time column 't'")

    t_src = raw["t"].to_numpy(dtype=float)
    grid = _grid(t_src)
    ego, gt, unknown = {}, {}, []
    for column in raw.columns.drop("t"):
        if column in OUT_OF_SCOPE:
            continue
        if column in OPTIONAL_EGO:
            ego[column] = _interpolate(t_src, pd.to_numeric(raw[column], errors="coerce"), grid)
        elif column in _BY_CSV_NAME:
            signal = _BY_CSV_NAME[column]
            (ego if signal.source == "ego" else gt)[signal.name] = _resample(t_src, _to_si(signal, raw[column]), grid, signal)
        else:
            unknown.append(column)

    index = pd.Index(grid, name="t")
    ego = pd.DataFrame(ego, index=index)
    gt = pd.DataFrame(gt, index=index)
    log = Log(ego, gt, derive_refs(ego, gt), _baselines(ego), unknown)
    if truth is not None:
        _apply_truth(log, pd.read_csv(truth) if isinstance(truth, (str, Path)) else truth)
    return log


def derive_refs(ego, gt):
    """Derive the `_ref` columns from gt. A gt signal the log lacks gives no column."""
    refs = pd.DataFrame(index=gt.index)
    for name, column in [
        ("vy_ref", "gt_vy"),
        ("r_ref", "gt_yaw_rate"),
        ("bank_ref", "gt_roll"),
        ("grade_ref", "gt_pitch"),
        ("ax_ref", "gt_ax"),
        ("ay_ref", "gt_ay"),
    ]:
        if column in gt:
            refs[name] = gt[column]
    if {"gt_vx", "gt_vy"} <= set(gt.columns):
        refs["beta_ref"] = np.arctan(gt["gt_vy"] / gt["gt_vx"].where(gt["gt_vx"].abs() >= MIN_VX_FOR_BETA_MPS))
    _derive_biases(ego, refs)
    return refs


def _derive_biases(ego, refs):
    for name, measured, reference in _BIAS_REFS:
        if measured in ego and reference in refs:
            refs[name] = ego[measured] - refs[reference]


def _apply_truth(log, truth):
    t_src = truth["t"].to_numpy(dtype=float)
    grid = log.refs.index.to_numpy()
    for column in truth.columns.drop("t"):
        resample = _hold if column == "hands_on_ref" else _interpolate
        log.refs[column] = resample(t_src, truth[column], grid)
        log.ref_tiers[column] = Tier.REFERENCE
    _derive_biases(log.ego, log.refs)
    for name, _, reference in _BIAS_REFS:
        if reference in truth.columns:
            log.ref_tiers[name] = Tier.REFERENCE


def score(tier, error, target):
    """Status text for a metric. Only a real reference can pass or fail."""
    if tier is Tier.NONE or error is None or np.isnan(error):
        return Tier.NONE.value
    if tier is Tier.APPROXIMATE:
        return Tier.APPROXIMATE.value
    return "Pass" if abs(error) <= target else "Fail"


def _strip_source_prefix(column):
    column = column.strip()
    for prefix in ("ego:", "gt:"):
        if column.startswith(prefix):
            return column[len(prefix):].strip()
    return column


def _to_si(signal, values):
    values = pd.to_numeric(values, errors="coerce")
    if signal.csv_name == "Road slope":
        return np.arctan(values / 100)
    return values * SCALE_TO_SI.get(signal.unit, 1.0)


def _grid(t_src):
    t_src = t_src[np.isfinite(t_src)]
    steps = int(np.floor((t_src.max() - t_src.min()) / DT_S + 1e-9))
    return t_src.min() + np.arange(steps + 1) * DT_S


def _resample(t_src, values, grid, signal):
    if signal.name == "gt_yaw":
        values = _unwrap(values)
    if signal.unit in HOLD_UNITS:
        return _hold(t_src, values, grid)
    return _interpolate(t_src, values, grid)


def _unwrap(values):
    # Interpolating across the +-180 deg jump would sweep through every heading.
    valid = values.notna()
    unwrapped = values.copy()
    unwrapped[valid] = np.unwrap(values[valid].to_numpy())
    return unwrapped


def _interpolate(t_src, values, grid):
    t_valid, y_valid = _valid_samples(t_src, values)
    if len(t_valid) == 0:
        return np.full_like(grid, np.nan)
    resampled = np.interp(grid, t_valid, y_valid, left=np.nan, right=np.nan)
    return np.where(_bracketing_gap(t_valid, grid) > MAX_GAP_S, np.nan, resampled)


def _hold(t_src, values, grid):
    t_valid, y_valid = _valid_samples(t_src, values)
    if len(t_valid) == 0:
        return np.full_like(grid, np.nan)
    previous = np.searchsorted(t_valid, grid + 1e-9, side="right") - 1
    held = y_valid[np.clip(previous, 0, None)]
    return np.where(_bracketing_gap(t_valid, grid) > MAX_GAP_S, np.nan, held)


def _valid_samples(t_src, values):
    y = np.asarray(values, dtype=float)
    keep = np.isfinite(t_src) & np.isfinite(y)
    order = np.argsort(t_src[keep])
    return t_src[keep][order], y[keep][order]


def _bracketing_gap(t_valid, grid):
    """Time between the source samples either side of each grid point, 0 on a sample."""
    right = np.searchsorted(t_valid, grid, side="left")
    t_right = np.append(t_valid, np.inf)[right]
    t_left = np.insert(t_valid, 0, -np.inf)[right]
    return np.where(np.isclose(t_right, grid), 0.0, t_right - t_left)


def _baselines(ego):
    """ECU estimates, shown as a labelled overlay. Never used as a reference."""
    columns = {"theta_ecu": "grade_ecu", "T_driver_ecu": "T_driver_ecu"}
    return ego[[c for c in columns if c in ego]].rename(columns=columns)
