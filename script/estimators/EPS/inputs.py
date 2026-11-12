"""Reads the cleaned ego logs. The only module that reads files."""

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
        ValueError: If a column of ``REQUIRED_COLUMNS`` is missing, naming it.
    """
    # TODO: read csv, check REQUIRED_COLUMNS, keep T_req if present
    raise NotImplementedError


def input_signal(logs: list[EpsLog]) -> str:
    """Picks the torque that drives the fit.

    Args:
        logs: Every log given.

    Returns:
        ``"T_req"`` if every log has it, else ``"T_EPS"``.
    """
    # TODO: T_req only when all logs carry it
    raise NotImplementedError
