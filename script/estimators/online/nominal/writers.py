"""Writes the online (a) trace and summary. The only module that writes files."""

import csv
from pathlib import Path
from typing import TYPE_CHECKING

from .trace import TRACE_COLUMNS

if TYPE_CHECKING:
    from .run import NominalOnlineResult


def write_all(out_dir: Path, result: "NominalOnlineResult") -> list[Path]:
    """Writes ``online-nominal-trace.csv`` and ``online-nominal-summary.csv``.

    Args:
        out_dir: Output folder.
        result: Result of ``run.identify``.

    Returns:
        Paths of the written files.
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    trace_path, summary_path = out_dir / "online-nominal-trace.csv", out_dir / "online-nominal-summary.csv"
    write_trace(result, trace_path)
    write_summary(result, summary_path)
    return [trace_path, summary_path]


def write_trace(result: "NominalOnlineResult", path: Path) -> None:
    """One row per sample, columns ``TRACE_COLUMNS``."""
    cols = result.trace.columns
    with Path(path).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(TRACE_COLUMNS)
        for i in range(len(cols["t"])):
            w.writerow([_fmt(c, cols[c][i]) for c in TRACE_COLUMNS])


def write_summary(result: "NominalOnlineResult", path: Path) -> None:
    """Columns ``parameter, final, std, prior, t_converged, note``."""
    s, p = result.summary, result.prior
    rows = [
        ["k", s.final["k"], s.std["k"], 1.0, s.t_converged["k"], ""],
        ["i_s", s.final["i_s"], s.std["i_s"], p.i_s0, s.t_converged["i_s"], ""],
        ["delta_off", s.final["delta_off"], s.std["delta_off"], 0.0, s.t_converged["delta_off"], "rad"],
        ["Cf", s.final["Cf"], s.std["k"] * p.Cf0, p.Cf0, s.t_converged["k"], "k·Cf0"],
        ["Cr", s.final["Cr"], s.std["k"] * p.Cr0, p.Cr0, s.t_converged["k"], "k·Cr0"],
        ["K_us", s.K_us, "", s.K_us_prior, "", "from final Cf, Cr; ratio Cf/Cr fixed by the prior"],
        ["Iz", p.Iz, "", p.Iz, "", f"fixed, source: {p.Iz_source}"],
        ["learn_fraction", s.learn_fraction, "", "", "", "share of samples with learning on"],
        ["b_r", s.b_r, "", "", "", "rad/s; gyro offset removed (standstill average or given)"],
    ]
    rows += [["warning", "", "", "", "", w] for w in p.warnings]
    with Path(path).open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["parameter", "final", "std", "prior", "t_converged", "note"])
        w.writerows([[_fmt("", v) for v in row] for row in rows])


def _fmt(name: str, value) -> str:
    """Formats one cell: ints for flags and indices, 6 significant digits otherwise, blank for None."""
    if value is None or value == "":
        return ""
    if isinstance(value, str):
        return value
    if name in ("segment", "gated", "shape_learn"):
        return str(int(value))
    return f"{float(value):.6g}"
