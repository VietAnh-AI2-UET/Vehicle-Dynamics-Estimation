"""Writes the evaluation tables, a Markdown report and figures. The only evaluate module that writes files."""

import csv
from pathlib import Path

import numpy as np

from ..EPS import writers as eps_writers
from ..nominal import writers as nominal_writers
from .data import SimData


def write_all(out_dir: Path, sim: SimData, nominal: dict, eps: dict) -> list[Path]:
    """Writes every table, the report and the figures.

    Args:
        out_dir: Output folder, e.g. ``data/online``.
        sim: Simulator data (truth for the tables).
        nominal: Output of ``experiments.nominal_experiments``.
        eps: Output of ``experiments.eps_experiments``.

    Returns:
        Paths of the written files.
    """
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    tables = {
        "offline-baseline": _offline_rows(sim, nominal["offline"]),
        "nominal-scores": _score_rows(nominal["runs"]),
        "nominal-excitation": nominal["excitation"],
        "nominal-wrong-prior": nominal["wrong_prior"],
        "eps-results": _eps_rows(eps),
    }
    written = []
    for name, rows in tables.items():
        path = out_dir / f"{name}.csv"
        _write_dicts(path, rows)
        written.append(path)
    written += nominal_writers.write_all(out_dir / "nominal-main", nominal["runs"]["main"].result)
    written += eps_writers.write_all(out_dir / "eps-drive", eps["drive"])
    written += eps_writers.write_all(out_dir / "eps-closed-loop", eps["closed_loop"])
    written += eps_writers.write_prior(out_dir / "eps-drive", eps["prior"])
    written += _figures(out_dir, nominal, eps)
    report = out_dir / "report.md"
    report.write_text(_report(tables))
    written.append(report)
    return written


def _offline_rows(sim: SimData, off) -> list[dict]:
    n = off.nominal
    return [{"parameter": k, "offline_iso": v, "true": sim.truth[k], "err_pct": 100 * (v - sim.truth[k]) / sim.truth[k]}
            for k, v in (("Cf0", n.Cf0), ("Cr0", n.Cr0), ("Iz", n.Iz), ("K_us", n.K_us))]


def _score_rows(runs: dict) -> list[dict]:
    rows = []
    for key, r in runs.items():
        for p, s in r.scores.items():
            rows.append({"run": r.label, "parameter": p, "final": s["final"], "true": r.truth[p], "err": s["err"],
                         "err_pct": s["err_pct"], "t_settle_5pct": s["t_settle"], "wobble_after": s["wobble"]})
        rows.append({"run": r.label, "parameter": "b_r (gyro offset, removed)", "final": r.result.summary.b_r})
    return rows


def _eps_rows(eps: dict) -> list[dict]:
    rows = []
    p = eps["prior"]
    rows.append({"case": "batch prior: step + sweep + ramp", "n": len(p.a_lat), "K_lat": p.prior.K_lat0, "u_fr": p.prior.u_fr0,
                 "note": "points per log: " + ", ".join(f"{k}={v}" for k, v in p.points_per_log.items())})
    for name, b in eps["prior_per_log"].items():
        rows.append({"case": f"batch, {name} alone", "n": b["n"], "K_lat": b["K_lat"], "u_fr": b["u_fr"], "note": ""})
    for key, label in (("drive", "online: normal drive, prior band ±30 %"), ("closed_loop", "online: closed-loop drive, no prior, min 1500 pts")):
        r = eps[key]
        c = r.trace.columns
        rows.append({"case": label, "n": int(c["accepted"].sum()), "K_lat": c["K_lat"][-1], "u_fr": c["u_fr"][-1],
                     "note": f"t_first_fit={r.t_first_fit}"})
    for k, g in eps["driver_gate"].items():
        rows.append({"case": f"driver_override, driver gate {k}", "n": g["n"], "K_lat": g["K_lat"], "u_fr": g["u_fr"], "note": ""})
    for label, rms in eps["control_check_rms_u"].items():
        rows.append({"case": f"control-law check with {label} values", "n": "", "K_lat": "", "u_fr": "",
                     "note": f"RMS(u − law) on closed-loop points = {rms:.4f}"})
    return rows


def _figures(out_dir: Path, nominal: dict, eps: dict) -> list[Path]:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    written = []
    r = nominal["runs"]["main"]
    c = r.result.trace.columns
    fig, axes = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
    for ax, (col, true, label) in zip(axes, (("Cf", r.truth["Cf"], "Cf [N/rad]"), ("Cr", r.truth["Cr"], "Cr [N/rad]"),
                                             ("i_s", r.truth["i_s"], "i_s [-]"), ("delta_off", r.truth["delta_off"], "delta_off [rad]"))):
        ax.plot(c["t"], c[col], lw=1, label="online")
        ct = nominal["runs"]["twist"].result.trace.columns
        ax.plot(ct["t"], ct[col], lw=1, label="online, twist correction")
        ax.axhline(true, color="k", ls="--", lw=1, label="truth")
        ax.set_ylabel(label)
        _shade_segments(ax, c, r.result.trace.segment_names)
    axes[0].legend(loc="upper right")
    axes[-1].set_xlabel("drive time [s]")
    fig.suptitle("Online (a): parameters over the normal drive")
    fig.tight_layout()
    written.append(_save(fig, out_dir / "nominal-main-trace.png"))

    fig, ax = plt.subplots(figsize=(7, 5))
    pts = eps["closed_loop"].trace.points
    ax.scatter(pts["a_lat"], pts["u"], s=2, alpha=0.3, label="accepted points (closed-loop drive)")
    a = np.linspace(-3, 3, 50)
    cl = eps["closed_loop"].trace.columns
    if np.isfinite(cl["K_lat"][-1]):
        ax.plot(a, a / cl["K_lat"][-1], "r", label=f"online TLS: K_lat={cl['K_lat'][-1]:.1f}")
    p = eps["prior"].prior
    if p.K_lat0 is not None:
        ax.plot(a, a / p.K_lat0, "k--", label=f"batch ISO prior: K_lat0={p.K_lat0:.1f}")
    ax.set_xlabel("a_lat [m/s²]")
    ax.set_ylabel("u = T_EPS / T_max [-]")
    ax.legend()
    ax.set_title("Online (d): torque vs lateral acceleration")
    fig.tight_layout()
    written.append(_save(fig, out_dir / "eps-cloud.png"))

    fig, axes = plt.subplots(2, 1, figsize=(10, 5), sharex=True)
    for key, label in (("drive", "normal drive (prior band)"), ("closed_loop", "closed-loop drive (no prior)")):
        cc = eps[key].trace.columns
        axes[0].plot(cc["t"], cc["K_lat"], label=label)
        axes[1].plot(cc["t"], cc["u_fr"], label=label)
    axes[0].set_ylabel("K_lat [m/s²]")
    axes[1].set_ylabel("u_fr [-]")
    axes[1].set_xlabel("drive time [s]")
    axes[0].legend()
    fig.tight_layout()
    written.append(_save(fig, out_dir / "eps-trace.png"))
    return written


def _shade_segments(ax, c, names):
    seg = c["segment"].astype(int)
    for i, name in enumerate(names):
        idx = np.flatnonzero(seg == i)
        if len(idx) == 0:
            continue
        if i % 2:
            ax.axvspan(c["t"][idx[0]], c["t"][idx[-1]], color="0.92", lw=0)
        if ax.get_subplotspec().is_first_row():
            ax.text(c["t"][idx[0]], 1.02, name, transform=ax.get_xaxis_transform(), fontsize=7)


def _save(fig, path: Path) -> Path:
    import matplotlib.pyplot as plt

    fig.savefig(path, dpi=110)
    plt.close(fig)
    return path


def _write_dicts(path: Path, rows: list[dict]) -> None:
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: _fmt(r.get(k)) for k in keys})


def _report(tables: dict) -> str:
    out = ["# Online (a) and (d) on simulator data", "",
           "Generated by `python -m script.estimators.online.evaluate`. Truth is used for scoring only.", ""]
    for name, rows in tables.items():
        keys = list(dict.fromkeys(k for r in rows for k in r))
        out += [f"## {name}", "", "| " + " | ".join(keys) + " |", "|" + " --- |" * len(keys)]
        out += ["| " + " | ".join(_fmt(r.get(k)) for k in keys) + " |" for r in rows]
        out.append("")
    return "\n".join(out)


def _fmt(v) -> str:
    if v is None:
        return ""
    if isinstance(v, (bool, np.bool_)):
        return "yes" if v else "no"
    if isinstance(v, (int, np.integer)):
        return str(int(v))
    if isinstance(v, (float, np.floating)):
        return "" if not np.isfinite(v) else f"{float(v):.4g}"
    return str(v)
