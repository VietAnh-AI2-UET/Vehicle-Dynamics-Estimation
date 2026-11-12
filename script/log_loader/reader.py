"""Reads raw CSV files. The only module that reads files."""

from pathlib import Path

import numpy as np

# One raw table: column name → values. Always has "t".
Table = dict[str, np.ndarray]


def read_csv(path: Path) -> Table:
    """Reads one wide CSV. Empty cells become NaN.

    Args:
        path: CSV file with a ``t`` column in seconds.

    Returns:
        Column name → values, names exactly as in the file.

    Raises:
        ValueError: If ``t`` is missing or the file has no rows.
    """
    # TODO: csv.reader, quoted names, "" → NaN, check t
    raise NotImplementedError


def check_required(ego: Table, features: list[str]) -> None:
    """Stops the run if a cleaned ego log lacks a column a feature needs (FR-A5, AC-15).

    Args:
        ego: Cleaned ego table (code names).
        features: Features to run, e.g. ``["a"]``. Keys of ``signals.REQUIRED_EGO``.

    Raises:
        ValueError: Naming every missing column and the feature that needs it.
    """
    # TODO: compare ego keys with REQUIRED_EGO[f] for each f
    raise NotImplementedError
