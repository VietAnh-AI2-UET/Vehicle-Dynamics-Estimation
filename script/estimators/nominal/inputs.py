"""Reads the cleaned ego logs and the measured parameters file.

This is the only module that reads files. It fails loudly on a missing
column or a missing measured row (FR-A5, AC-15).
"""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

# Columns (a) reads from a cleaned ego log (M12 names, SI units, 100 Hz).
REQUIRED_COLUMNS: tuple[str, ...] = ("t", "delta_sw", "a_y", "r", "v")

# Rows that must be in the measured parameters file.
REQUIRED_MEASURED: tuple[str, ...] = ("m", "lf", "lr", "steering_ratio")


@dataclass
class EgoLog:
    """The columns (a) uses from one cleaned ego log, in SI units.

    Attributes:
        name: Manoeuvre name: ``"circle"``, ``"step"`` or ``"sweep"``.
        t: Time in s.
        delta_sw: Steering wheel angle in rad.
        a_y: Lateral acceleration, raw, in m/s².
        r: Yaw rate, raw, in rad/s.
        v: Vehicle speed in m/s.
    """

    name: str
    t: np.ndarray
    delta_sw: np.ndarray
    a_y: np.ndarray
    r: np.ndarray
    v: np.ndarray


@dataclass
class MeasuredParams:
    """Parameters measured in the workshop. Held fixed, never estimated or scored.

    Attributes:
        m: Mass in kg.
        lf: CoG to front axle in m.
        lr: CoG to rear axle in m.
        steering_ratio: Steering wheel angle / road wheel angle (``i_s``).
        Iz: Yaw inertia in kg·m², or None when not measured (then estimated).
    """

    m: float
    lf: float
    lr: float
    steering_ratio: float
    Iz: float | None = None

    @property
    def wheelbase(self) -> float:
        """Wheelbase ``L = lf + lr`` in m."""
        return self.lf + self.lr


def load_measured(path: Path) -> MeasuredParams:
    """Reads the measured parameters file (columns ``parameter``, ``value``, ``source``).

    Args:
        path: Path to the csv file, e.g. ``vehicle-measured.csv``.

    Returns:
        The measured parameters. ``Iz`` is set only if the file has an ``Iz`` row.

    Raises:
        ValueError: If a row of ``REQUIRED_MEASURED`` is missing, naming it.
    """
    path = Path(path)
    rows: dict[str, float] = {}
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        _check_present(list(reader.fieldnames or []), ("parameter", "value"), path)
        for row in reader:
            name = (row["parameter"] or "").strip()
            if not name:
                continue
            try:
                rows[name] = float(row["value"])
            except (TypeError, ValueError):
                raise ValueError(f"{path}: row '{name}' has a non-numeric value {row['value']!r}") from None
    _check_present(list(rows), REQUIRED_MEASURED, path)
    return MeasuredParams(
        m=rows["m"],
        lf=rows["lf"],
        lr=rows["lr"],
        steering_ratio=rows["steering_ratio"],
        Iz=rows.get("Iz"),
    )


def load_log(path: Path | None, name: str) -> EgoLog | None:
    """Reads one cleaned ego log, keeping only ``REQUIRED_COLUMNS``.

    Args:
        path: Path to the cleaned csv, or None when the log was not given.
        name: Manoeuvre name stored in the result.

    Returns:
        The log, or None when ``path`` is None.

    Raises:
        ValueError: If a column of ``REQUIRED_COLUMNS`` is missing, naming it.
    """
    if path is None:
        return None
    path = Path(path)
    with path.open(newline="") as f:
        reader = csv.reader(f)
        header = [h.strip() for h in next(reader, [])]
        _check_present(header, REQUIRED_COLUMNS, path)
        index = [header.index(c) for c in REQUIRED_COLUMNS]
        rows = [[row[i] for i in index] for row in reader if row]
    if not rows:
        raise ValueError(f"{path}: log has no data rows")
    try:
        data = np.array(rows, dtype=float)
    except ValueError:
        raise ValueError(f"{path}: log has a non-numeric value in {', '.join(REQUIRED_COLUMNS)}") from None
    return EgoLog(name=name, **{c: data[:, k] for k, c in enumerate(REQUIRED_COLUMNS)})


def _check_present(found: list[str], required: tuple[str, ...], source: Path) -> None:
    """Fails if any required name is missing.

    Args:
        found: Column names or parameter rows found in the file.
        required: Names that must be present.
        source: File path, used in the error message.

    Raises:
        ValueError: Listing every missing name and the file it is missing from.
    """
    missing = [name for name in required if name not in found]
    if missing:
        raise ValueError(f"{source}: missing required {', '.join(missing)}")


def from_table(table: dict[str, np.ndarray], name: str) -> EgoLog:
    """Builds an ``EgoLog`` from a cleaned M12 table in memory (the UI path).

    Args:
        table: ``log_loader`` ego table (code names, SI, 100 Hz).
        name: Manoeuvre name stored in the result.

    Returns:
        The log, keeping only ``REQUIRED_COLUMNS``.

    Raises:
        ValueError: If a column of ``REQUIRED_COLUMNS`` is missing, naming it.
    """
    _check_present(list(table), REQUIRED_COLUMNS, Path(f"{name} log"))
    return EgoLog(name=name, **{c: table[c] for c in REQUIRED_COLUMNS})
