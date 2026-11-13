"""Reads the cleaned ego logs. The only module that reads files."""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Columns every log must have (M12 names, SI units, 100 Hz).
REQUIRED_COLUMNS: tuple[str, ...] = ("t", "delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "v")

# Read when present. Missing T_req → fit from T_EPS instead (FR-D2, FR-U12).
OPTIONAL_COLUMNS: tuple[str, ...] = ("T_req",)


@dataclass
class EpsLog:
    """The columns (d) uses from one cleaned ego log, SI units.

    Attributes:
        name: ``"step"``, ``"sweep"`` or ``"ramp"``.
        t: Time in s.
        delta_sw: Steering wheel angle in rad.
        delta_sw_dot: Steering wheel speed in rad/s.
        T_sens: Torsion bar torque in Nm.
        T_EPS: Steering motor torque in Nm.
        v: Vehicle speed in m/s.
        T_req: Controller torque request in Nm, or None when not logged.
    """

    name: str
    t: np.ndarray
    delta_sw: np.ndarray
    delta_sw_dot: np.ndarray
    T_sens: np.ndarray
    T_EPS: np.ndarray
    v: np.ndarray
    T_req: np.ndarray | None = None


def load_log(path: Path | None, name: str) -> EpsLog | None:
    """Reads one cleaned ego log, keeping only the columns (d) uses.

    Args:
        path: Path to the cleaned csv, or None when the log was not given.
        name: Manoeuvre name stored in the result.

    Returns:
        The log, or None when ``path`` is None.

    Raises:
        ValueError: If a column of ``REQUIRED_COLUMNS`` is missing, has no rows,
            or holds an empty / NaN value (the fit cannot run through gaps).
    """
    if path is None:
        return None
    path = Path(path)
    with path.open(newline="") as f:
        rows = list(csv.reader(f))
    if len(rows) < 2:
        raise ValueError(f"{path}: log has no data rows")
    header = [h.strip() for h in rows[0]]
    missing = [c for c in REQUIRED_COLUMNS if c not in header]
    if missing:
        raise ValueError(f"{path}: missing required {', '.join(missing)}")

    wanted = list(REQUIRED_COLUMNS) + [c for c in OPTIONAL_COLUMNS if c in header]
    data = {}
    for c in wanted:
        i = header.index(c)
        try:
            data[c] = np.array([float(r[i]) if r[i].strip() else np.nan for r in rows[1:] if r])
        except ValueError:
            raise ValueError(f"{path}: column {c} has a non-numeric value") from None
        if np.isnan(data[c]).any():
            raise ValueError(f"{path}: column {c} has empty or NaN values")
    return EpsLog(name=name, **data)


def input_signal(logs: list[EpsLog]) -> str:
    """Picks the torque that drives the fit.

    Args:
        logs: Every log given.

    Returns:
        ``"T_req"`` if every log has it, else ``"T_EPS"``.
    """
    return "T_req" if all(log.T_req is not None for log in logs) else "T_EPS"
