"""Reads raw CSV files. The only module that reads files."""

import csv
from pathlib import Path

import numpy as np

from .signals import REQUIRED_EGO

# One raw table: column name → values. Always has "t".
Table = dict[str, np.ndarray]


def read_csv(path: Path) -> Table:
    """Reads one wide CSV. Empty cells become NaN.

    Args:
        path: CSV file with a ``t`` column in seconds.

    Returns:
        Column name → values, names exactly as in the file.

    Raises:
        ValueError: If ``t`` is missing, the file has no rows, or a cell is not a number.
    """
    path = Path(path)
    with path.open(newline="") as f:
        rows = [r for r in csv.reader(f) if r]
    if len(rows) < 2:
        raise ValueError(f"{path}: no data rows")
    header = [h.strip() for h in rows[0]]
    if "t" not in header:
        raise ValueError(f"{path}: missing required t")

    table: Table = {}
    for i, name in enumerate(header):
        try:
            table[name] = np.array([float(r[i]) if r[i].strip() else np.nan for r in rows[1:]])
        except ValueError:
            raise ValueError(f"{path}: column {name!r} has a non-numeric value") from None
    return table


def check_required(ego: Table, features: list[str]) -> None:
    """Stops the run if a cleaned ego log lacks a column a feature needs (FR-A5, AC-15).

    A column with only NaN counts as missing.

    Args:
        ego: Cleaned ego table (code names).
        features: Features to run, e.g. ``["a"]``. Keys of ``signals.REQUIRED_EGO``.

    Raises:
        ValueError: Naming every missing column and the feature that needs it.
    """
    problems = []
    for feature in features:
        missing = sorted(c for c in REQUIRED_EGO[feature] if c not in ego or np.isnan(ego[c]).all())
        if missing:
            problems.append(f"({feature}) needs {', '.join(missing)}")
    if problems:
        raise ValueError("ego log is missing columns: " + "; ".join(problems))
