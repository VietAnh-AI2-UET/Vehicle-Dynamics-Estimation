"""Reads cleaned ego csv files (Log Loader output) into column tables. Only reads, never writes."""

import csv
from pathlib import Path

import numpy as np


def read_columns(path: Path, required: tuple[str, ...], optional: tuple[str, ...] = ()) -> dict[str, np.ndarray]:
    """Reads the wanted columns of one cleaned ego csv.

    Args:
        path: Cleaned ego csv (code names, SI, 100 Hz).
        required: Columns that must be present.
        optional: Columns read when present.

    Returns:
        Column name → values. Empty cells become NaN.

    Raises:
        ValueError: If a required column is missing, a value is not numeric, or there are no rows.
    """
    path = Path(path)
    with path.open(newline="") as f:
        rows = [r for r in csv.reader(f) if r]
    if len(rows) < 2:
        raise ValueError(f"{path}: log has no data rows")
    header = [h.strip() for h in rows[0]]
    missing = [c for c in required if c not in header]
    if missing:
        raise ValueError(f"{path}: missing required {', '.join(missing)}")
    table = {}
    for c in required + optional:
        if c not in header:
            continue
        i = header.index(c)
        try:
            table[c] = np.array([float(r[i]) if r[i].strip() else np.nan for r in rows[1:]])
        except ValueError:
            raise ValueError(f"{path}: column {c} has a non-numeric value") from None
    return table


def check_columns(table: dict[str, np.ndarray], required: tuple[str, ...], name: str) -> None:
    """Fails if a required column is missing or holds NaN (the filters cannot run through gaps).

    Args:
        table: Column table.
        required: Columns that must be present and complete.
        name: Log name for the error message.

    Raises:
        ValueError: Naming every missing or incomplete column.
    """
    missing = [c for c in required if c not in table]
    if missing:
        raise ValueError(f"{name} log: missing required {', '.join(missing)}")
    gaps = [c for c in required if np.isnan(np.asarray(table[c], dtype=float)).any()]
    if gaps:
        raise ValueError(f"{name} log: column(s) {', '.join(gaps)} have empty or NaN values")
