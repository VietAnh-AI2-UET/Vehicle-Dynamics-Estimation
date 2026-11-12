"""Writes the cleaned files. The only module that writes files."""

from pathlib import Path
from typing import TYPE_CHECKING

from .reader import Table

if TYPE_CHECKING:
    from .run import Log


def write_all(out_dir: Path, name: str, log: "Log") -> list[Path]:
    """Writes every file of one log: ego, and gt, refs, tiers when present.

    Args:
        out_dir: Output folder, e.g. ``data/clean``.
        name: Log name, used as file prefix.
        log: Result of ``run.load``.

    Returns:
        Paths of the written files.
    """
    # TODO: mkdir, write_table for each part, write_tiers
    raise NotImplementedError


def write_table(table: Table, path: Path) -> None:
    """Writes a table as csv, ``t`` first, NaN as empty cell.

    Args:
        table: Column name → values.
        path: Output file.
    """
    # TODO: header, rows
    raise NotImplementedError


def write_tiers(tiers: dict[str, str], path: Path) -> None:
    """Writes ``<name>-ref-tiers.csv`` (``column, tier``).

    Args:
        tiers: Tier per ref column.
        path: Output file.
    """
    # TODO: one row per ref column
    raise NotImplementedError
