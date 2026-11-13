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
        rows = [r for r in csv.reader(f) if r]
    if len(rows) < 2:
        raise ValueError(f"{path}: log has no data rows")
    header = [h.strip() for h in rows[0]]
    table = {}
    for i, c in enumerate(header):
        if c not in REQUIRED_COLUMNS + OPTIONAL_COLUMNS:
            continue
        try:
            table[c] = np.array([float(r[i]) if r[i].strip() else np.nan for r in rows[1:]])
        except ValueError:
            raise ValueError(f"{path}: column {c} has a non-numeric value") from None
    try:
        return from_table(table, name)
    except ValueError as err:
        raise ValueError(f"{path}: {err}") from None


def input_signal(logs: list[EpsLog]) -> str:
    """Picks the torque that drives the fit.

    Args:
        logs: Every log given.

    Returns:
        ``"T_req"`` if every log has it, else ``"T_EPS"``.
    """
    return "T_req" if all(log.T_req is not None for log in logs) else "T_EPS"


def from_table(table: dict[str, np.ndarray], name: str) -> EpsLog:
    """Builds an ``EpsLog`` from a cleaned M12 table in memory (the UI path).

    Same checks as ``load_log``: required columns present, no NaN.

    Args:
        table: ``log_loader`` ego table (code names, SI, 100 Hz).
        name: Manoeuvre name stored in the result.

    Returns:
        The log, with ``T_req`` when the table has it.

    Raises:
        ValueError: If a required column is missing or has NaN, naming it.
    """
    missing = [c for c in REQUIRED_COLUMNS if c not in table]
    if missing:
        raise ValueError(f"{name} log: missing required {', '.join(missing)}")
    for c in REQUIRED_COLUMNS + OPTIONAL_COLUMNS:
        if c in table and np.isnan(table[c]).any():
            raise ValueError(f"{name} log: column {c} has empty or NaN values")
    return EpsLog(name=name, **{c: table[c] for c in REQUIRED_COLUMNS}, T_req=table.get("T_req"))
