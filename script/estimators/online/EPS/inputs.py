"""Reads cleaned drive logs for online (d) and the offline prior file. The only module that reads files."""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ..common.reader import check_columns, read_columns

# Columns every log must have (M12 names, SI, 100 Hz).
REQUIRED_COLUMNS: tuple[str, ...] = ("t", "v", "r", "delta_sw_dot", "T_EPS", "T_sens")

# Read when present: controller request (preferred input), ECU driver torque (gate), road roll.
OPTIONAL_COLUMNS: tuple[str, ...] = ("T_req", "T_driver_ecu", "roll")


@dataclass
class EpsOnlineLog:
    """One drive segment for online (d).

    Attributes:
        name: Segment name.
        t: Time in s.
        v: Speed in m/s.
        r: Yaw rate in rad/s.
        delta_sw_dot: Steering wheel speed in rad/s (quasi-steady gate).
        T_EPS: Steering motor torque in Nm.
        T_sens: Torsion-bar torque in Nm (driver gate).
        T_req: Controller torque request in Nm, or None.
        T_driver_ecu: ECU driver torque estimate in Nm, or None.
        roll: Road roll in rad, or None (then taken as 0).
    """

    name: str
    t: np.ndarray
    v: np.ndarray
    r: np.ndarray
    delta_sw_dot: np.ndarray
    T_EPS: np.ndarray
    T_sens: np.ndarray
    T_req: np.ndarray | None = None
    T_driver_ecu: np.ndarray | None = None
    roll: np.ndarray | None = None


def from_table(table: dict[str, np.ndarray], name: str) -> EpsOnlineLog:
    """Builds one segment from a cleaned M12 table in memory (the UI path).

    Optional columns that hold NaN are treated as absent.

    Args:
        table: ``log_loader`` ego table.
        name: Segment name.

    Returns:
        The segment.

    Raises:
        ValueError: If a required column is missing or has NaN.
    """
    check_columns(table, REQUIRED_COLUMNS, name)
    opt = {}
    for c in OPTIONAL_COLUMNS:
        values = table.get(c)
        if values is not None and not np.isnan(np.asarray(values, dtype=float)).any():
            opt[c] = np.asarray(values, dtype=float)
    return EpsOnlineLog(name=name, **{c: np.asarray(table[c], dtype=float) for c in REQUIRED_COLUMNS}, **opt)


def load_log(path: Path) -> EpsOnlineLog:
    """Reads one cleaned ego csv as a segment named after the file."""
    path = Path(path)
    table = read_columns(path, REQUIRED_COLUMNS, OPTIONAL_COLUMNS)  # its errors already name the file
    try:
        return from_table(table, path.stem.removesuffix("-ego"))
    except ValueError as err:
        raise ValueError(f"{path}: {err}") from None


def input_signal(logs: list[EpsOnlineLog]) -> str:
    """``"T_req"`` if every log has it, else ``"T_EPS"`` (same rule as offline (d))."""
    return "T_req" if all(log.T_req is not None for log in logs) else "T_EPS"


def load_prior(path: Path) -> dict[str, float]:
    """Reads ``online-eps-prior.csv`` (columns ``parameter, value``) → ``{"K_lat0": .., "u_fr0": ..}``."""
    with Path(path).open(newline="") as f:
        out = {}
        for row in csv.DictReader(f):
            try:
                out[row["parameter"].strip()] = float(row["value"])
            except (TypeError, ValueError):
                continue
        return out
