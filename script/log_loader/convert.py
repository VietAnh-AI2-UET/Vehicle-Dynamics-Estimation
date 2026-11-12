"""Renames raw columns to code names and converts them to SI."""

from .reader import Table


def to_code_names(raw: Table, source: str) -> Table:
    """Keeps known signals of one source, renamed to their code names.

    Drops ``OUT_OF_SCOPE`` columns. Keeps ``OPTIONAL_EGO`` columns as they are (ego only).

    Args:
        raw: Table straight from ``reader.read_csv``.
        source: ``"ego"`` or ``"gt"``.

    Returns:
        Code name → values, still in CSV units. Always has ``t``.
    """
    # TODO: look up BY_CSV_NAME, keep matching source, skip unknown
    raise NotImplementedError


def to_si(table: Table) -> Table:
    """Converts every column to SI.

    Scale by ``SCALE_TO_SI``; ``PERCENT_ANGLE`` columns use ``atan(x / 100)``.

    Args:
        table: Output of ``to_code_names``.

    Returns:
        Same columns, SI units.
    """
    # TODO: per column, find its Signal unit, apply the conversion
    raise NotImplementedError
