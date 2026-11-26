"""Writes the cleaned files. The only module that writes files."""

import csv
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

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
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = [out_dir / f"{name}-ego.csv"]
    write_table(log.ego, written[-1])
    if log.gt is not None:
        written.append(out_dir / f"{name}-gt.csv")
        write_table(log.gt, written[-1])
    if len(log.refs) > 1:  # more than just t
        written.append(out_dir / f"{name}-refs.csv")
        write_table(log.refs, written[-1])
        written.append(out_dir / f"{name}-ref-tiers.csv")
        write_tiers(log.tiers, written[-1])
    return written


def write_table(table: Table, path: Path) -> None:
    """Writes a table as csv, ``t`` first, NaN as empty cell.

    Args:
        table: Column name → values.
        path: Output file.
    """
    names = ["t"] + [n for n in table if n != "t"]
    columns = [table[n] for n in names]
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(names)
        for k in range(len(table["t"])):
            writer.writerow(["" if np.isnan(c[k]) else f"{c[k]:.10g}" for c in columns])


def write_tiers(tiers: dict[str, str], path: Path) -> None:
    """Writes ``<name>-ref-tiers.csv`` (``column, tier``).

    Args:
        tiers: Tier per ref column.
        path: Output file.
    """
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["column", "tier"])
        writer.writerows(tiers.items())
