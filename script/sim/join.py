"""Joins segment logs into one drive log, like a real car would record it.

The simulator runs one manoeuvre per config, so a long drive comes out as one ego log
per segment. ``join`` puts them in one file: time runs on across the joins, and a
``Segment`` column names the piece each row came from. Readers cut the drive at each
change of ``Segment``, because the car's motion jumps there (the pieces were simulated
apart).
"""

import csv
from pathlib import Path

SEGMENT_COLUMN = "Segment"


def join(logs: list[Path], out: Path) -> Path:
    """Writes the logs one after another into ``out``.

    Args:
        logs: Segment logs in drive order (``<name>-ego.csv``, ``-gt.csv`` or ``-sim-truth.csv``),
            ``t`` first. A column only some segments have is empty in the others (not modelled there).
        out: The joined csv.

    Returns:
        ``out``.

    Raises:
        ValueError: If no log is given, or a log does not start with ``t``.
    """
    if not logs:
        raise ValueError("no segment log to join")
    pieces = []
    for path in logs:
        with Path(path).open(newline="") as src:
            reader = csv.reader(src)
            head = next(reader)
            pieces.append((Path(path), head, list(reader)))
        if head[0] != "t":
            raise ValueError(f"{Path(path).name}: first column must be t")
    header = list(dict.fromkeys(c for _, head, _ in pieces for c in head))  # all columns, first-seen order
    out.parent.mkdir(parents=True, exist_ok=True)
    t_end = None
    with out.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([*header, SEGMENT_COLUMN])
        for path, head, rows in pieces:
            if not rows:
                continue
            where = [head.index(c) if c in head else None for c in header[1:]]
            t = [float(r[0]) for r in rows]
            dt = t[1] - t[0] if len(t) > 1 else 0.01
            shift = -t[0] if t_end is None else t_end + dt - t[0]  # start one sample after the last piece
            name = segment_name(path)
            for r, ti in zip(rows, t):
                writer.writerow([repr(round(ti + shift, 6)), *("" if i is None else r[i] for i in where), name])
            t_end = t[-1] + shift
    return out


def segment_name(path: Path) -> str:
    """``ld01_straight_60-sim-truth.csv`` → ``ld01_straight_60``."""
    stem = path.stem
    for suffix in ("-sim-truth", "-ego", "-gt"):
        stem = stem.removesuffix(suffix)
    return stem
