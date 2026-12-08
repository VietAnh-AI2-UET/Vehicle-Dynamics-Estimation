"""Reads the measured file, the offline nominal set and the cleaned drive logs. The only module that reads files."""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ...nominal.inputs import MeasuredParams, load_measured  # noqa: F401  (re-exported for callers)
from ..common.reader import check_columns, read_columns

# Columns online (a) reads from a cleaned ego log (M12 names, SI, 100 Hz).
REQUIRED_COLUMNS: tuple[str, ...] = ("t", "delta_sw", "r", "v", "a_y")

# Read when present: torsion-bar torque, for the optional twist correction (config ``k_tbar``).
OPTIONAL_COLUMNS: tuple[str, ...] = ("T_sens",)


@dataclass
class OnlineLog:
    """One drive segment. Each segment restarts vy and r; learned parameters carry over.

    Attributes:
        name: Segment name, e.g. ``"lane_keep"``.
        t: Time in s.
        delta_sw: Steering wheel angle in rad.
        r: Yaw rate, raw, in rad/s.
        v: Vehicle speed in m/s.
        a_y: Lateral acceleration, raw, in m/s².
        T_sens: Torsion-bar torque in Nm, or None.
    """

    name: str
    t: np.ndarray
    delta_sw: np.ndarray
    r: np.ndarray
    v: np.ndarray
    a_y: np.ndarray
    T_sens: np.ndarray | None = None


def from_table(table: dict[str, np.ndarray], name: str) -> OnlineLog:
    """Builds one segment from a cleaned M12 table in memory (the UI path).

    Args:
        table: ``log_loader`` ego table.
        name: Segment name.

    Returns:
        The segment.

    Raises:
        ValueError: If a required column is missing or has NaN.
    """
    check_columns(table, REQUIRED_COLUMNS, name)
    T_sens = table.get("T_sens")
    if T_sens is not None and np.isnan(np.asarray(T_sens, dtype=float)).any():
        T_sens = None
    return OnlineLog(
        name=name, **{c: np.asarray(table[c], dtype=float) for c in REQUIRED_COLUMNS},
        T_sens=None if T_sens is None else np.asarray(T_sens, dtype=float),
    )


def load_log(path: Path) -> OnlineLog:
    """Reads one cleaned ego csv as a segment named after the file.

    Args:
        path: Cleaned ego csv.

    Returns:
        The segment.
    """
    path = Path(path)
    table = read_columns(path, REQUIRED_COLUMNS, OPTIONAL_COLUMNS)  # its errors already name the file
    try:
        return from_table(table, path.stem.removesuffix("-ego"))
    except ValueError as err:
        raise ValueError(f"{path}: {err}") from None


def load_nominal_set(path: Path) -> dict[str, float]:
    """Reads ``nominal-set.csv`` from offline (a) (columns ``parameter, value``).

    Args:
        path: The file.

    Returns:
        Parameter → value, e.g. ``{"Cf0": ..., "Cr0": ..., "Iz": ...}``.
    """
    with Path(path).open(newline="") as f:
        return {row["parameter"].strip(): float(row["value"]) for row in csv.DictReader(f) if row.get("parameter")}
