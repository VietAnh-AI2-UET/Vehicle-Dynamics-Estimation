"""Writes the online (d) trace, summary, points and batch prior. The only module that writes files."""

import csv
from pathlib import Path
from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:
    from .prior import PriorFit
    from .run import EpsOnlineResult


def write_all(out_dir: Path, result: "EpsOnlineResult") -> list[Path]:
    """Writes ``online-eps-trace.csv``, ``online-eps-summary.csv`` and ``online-eps-points.csv``.

    Args:
        out_dir: Output folder.
        result: Result of ``run.identify``.

    Returns:
        Paths of the written files.
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    paths = [out_dir / "online-eps-trace.csv", out_dir / "online-eps-summary.csv", out_dir / "online-eps-points.csv"]
    cols = result.trace.columns
    names = ["t", "segment", "K_lat", "u_fr", "K_lat_fit", "u_fr_fit"] + [c for c in cols if c.startswith("n_b")]
    names += ["fitted", "accepted"]
    _write_columns(paths[0], {c: cols[c] for c in names})
    write_summary(result, paths[1])
    _write_columns(paths[2], result.trace.points)
    return paths


def write_summary(result: "EpsOnlineResult", path: Path) -> None:
    """Columns ``parameter, value, note``."""
    c = result.trace.columns
    rows = [
        ["K_lat", c["K_lat"][-1], "m/s² per unit u; final"],
        ["u_fr", c["u_fr"][-1], "u; final"],
        ["K_lat0", result.prior.K_lat0, "offline batch value (start + band centre)"],
        ["u_fr0", result.prior.u_fr0, "offline batch value"],
        ["t_first_fit", result.t_first_fit, "s; blank = never had enough points"],
        ["n_accepted", int(c["accepted"].sum()), "samples that passed every gate"],
        ["n_samples", len(c["t"]), ""],
        ["input_signal", result.input_signal, ""],
    ]
    rows += [["warning", "", w] for w in result.warnings]
    _write_rows(path, ["parameter", "value", "note"], rows)


def write_prior(out_dir: Path, fit: "PriorFit") -> list[Path]:
    """Writes ``online-eps-prior.csv`` (columns ``parameter, value, note``)."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    path = out_dir / "online-eps-prior.csv"
    rows = [
        ["K_lat0", fit.prior.K_lat0, "blank = not enough points"],
        ["u_fr0", fit.prior.u_fr0, ""],
        ["n_points", len(fit.a_lat), "pooled accepted points"],
        ["input_signal", fit.input_signal, ""],
    ]
    rows += [[f"n_points_{name}", n, "accepted points from this log"] for name, n in fit.points_per_log.items()]
    _write_rows(path, ["parameter", "value", "note"], rows)
    return [path]


def _write_columns(path: Path, cols: dict[str, np.ndarray]) -> None:
    """Writes equal-length columns, one row per index."""
    names = list(cols)
    n = len(next(iter(cols.values()))) if cols else 0
    with Path(path).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(names)
        for i in range(n):
            w.writerow([_fmt(c, cols[c][i]) for c in names])


def _write_rows(path: Path, header: list[str], rows: list[list]) -> None:
    with Path(path).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(header)
        w.writerows([[_fmt("", v) for v in row] for row in rows])


def _fmt(name: str, value) -> str:
    """Ints for flags/counters, 6 significant digits otherwise, blank for None/NaN."""
    if value is None:
        return ""
    if isinstance(value, str):
        return value
    v = float(value)
    if np.isnan(v):
        return ""
    if name in ("segment", "fitted", "accepted", "bucket") or name.startswith("n_b") or isinstance(value, (int, np.integer)):
        return str(int(v))
    return f"{v:.6g}"
