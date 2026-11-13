"""Renames raw columns to code names and converts them to SI."""

import numpy as np

from .reader import Table
from .signals import BY_CSV_NAME, BY_NAME, OPTIONAL_EGO, PERCENT_ANGLE, SCALE_TO_SI


def to_code_names(raw: Table, source: str) -> Table:
    """Keeps known signals of one source, renamed to their code names.

    Drops ``OUT_OF_SCOPE`` columns. Keeps ``OPTIONAL_EGO`` columns as they are (ego only).

    Args:
        raw: Table straight from ``reader.read_csv``.
        source: ``"ego"`` or ``"gt"``.

    Returns:
        Code name → values, still in CSV units. Always has ``t``.
    """
    out: Table = {"t": raw["t"]}
    for name, values in raw.items():
        signal = BY_CSV_NAME.get(name)
        if signal is not None and signal.source == source:
            out[signal.name] = values
        elif source == "ego" and name in OPTIONAL_EGO:
            out[name] = values
    return out  # anything else (unknown, OUT_OF_SCOPE, other source) is dropped


def to_si(table: Table) -> Table:
    """Converts every column to SI.

    Scale by ``SCALE_TO_SI``; ``PERCENT_ANGLE`` columns use ``atan(x / 100)``.

    Args:
        table: Output of ``to_code_names``.

    Returns:
        Same columns, SI units.
    """
    out: Table = {}
    for name, values in table.items():
        unit = BY_NAME[name].unit if name in BY_NAME else None
        if name in PERCENT_ANGLE:
            out[name] = np.arctan(values / 100)
        elif unit in SCALE_TO_SI:
            out[name] = values * SCALE_TO_SI[unit]
        else:
            out[name] = values
    return out
