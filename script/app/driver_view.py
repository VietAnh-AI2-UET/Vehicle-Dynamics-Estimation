"""Driver plots and post-replay scoring on exact simulator timestamps."""

from collections import Counter

import numpy as np
import plotly.graph_objects as go

from . import figures, tables


def _unavailable(point):
    return f"Unavailable · {point.reason.value} ({point.blocking_input})"


def plots(run, refs):
    t = run["t"]
    torque = figures.estimate_vs_ref(t, run["T_driver"], refs.get("T_driver_ref"), "Driver torque (Nm)")
    torque.data[0].name = "T_driver estimate"
    if len(torque.data) > 1:
        torque.data[1].name = "T_driver_ref"

    ego = run["driver_ego"]
    recorded = figures.overlay(ego["t"], {key: ego.get(key) for key in ("T_sens", "T_EPS", "T_driver_ecu", "T_LKA")},
                               "Ego steering torque (Nm)", note="T_driver_ecu is the ECU baseline")

    flags = run["hands_on"]
    hands = go.Figure(go.Scatter(x=t, y=np.where(np.isfinite(flags), flags, -1), name="Hands-on estimate",
                                line=dict(color="#e0b44c", shape="hv")))
    if "hands_on_ref" in refs:
        ref = refs["hands_on_ref"]
        hands.add_scatter(x=t, y=np.where(np.isin(ref, (0, 1)), ref, np.nan), name="Scheduled hands-on",
                          line=dict(color="#dfe5eb", dash="dash", shape="hv"))
        false_on = (ref == 0) & (flags == 1)
        if false_on.any():
            hands.add_scatter(x=t[false_on], y=flags[false_on], mode="markers", name="Báo ON nhầm",
                              marker=dict(color="#f16e67", symbol="x", size=8),
                              hovertemplate="%{x:.2f} s · dự đoán ON, lịch OFF<extra></extra>")
    if "driver_grip_ref" in refs:
        grip = refs["driver_grip_ref"]
        hands.add_scatter(x=t, y=np.where((0 <= grip) & (grip <= 1), grip, np.nan),
                          name="Simulated grip (0–1)", line=dict(color="#8bc7ef", dash="dot"),
                          hovertemplate="%{x:.3f} s<br>Simulated grip: %{y:.3f}<extra></extra>")

    if run["driver_results"]:
        details = [("Torque available · classification pending" if point.valid else _unavailable(point))
                   for point in run["driver_results"]]
    else:
        details = [f"Unavailable · {run['driver_reason']}"] * len(t)
    unknown = ~np.isfinite(flags)
    if unknown.any():
        hands.add_scatter(x=t[unknown], y=np.full(unknown.sum(), -1), name="Unknown", mode="markers",
                          marker=dict(color="#ee9475", size=5), text=np.asarray(details)[unknown],
                          hovertemplate="%{x:.3f} s<br>Unknown<br>%{text}<extra></extra>")
    hands.update_layout(**figures._titled("Hands-on"), xaxis_title="Time (s)")
    hands.update_yaxes(range=[-1.2, 1.2], tickvals=[-1, 0, 1], ticktext=["Unknown", "Hands-off", "Hands-on"])
    if "hands_on_ref" in refs:
        ref = refs["hands_on_ref"]
        releases = np.flatnonzero((ref[:-1] == 1) & (ref[1:] == 0)) + 1
        if releases.size:
            release_t = t[releases[0]]
            hands.update_layout(margin_b=88, updatemenus=[dict(type="buttons", direction="right",
                x=0, xanchor="left", y=-.24, yanchor="top", showactive=False, buttons=[
                    dict(label="Lần nhả đầu", method="relayout", args=[{"xaxis.range":
                         [max(t[0],release_t-.25), min(t[-1],release_t+.50)]}]),
                    dict(label="Toàn bộ", method="relayout", args=[{"xaxis.autorange":True}]),
                ])])
    override = run["override"]
    if not np.isfinite(override).any():
        intervention = figures.empty("Override · Unknown. Cần mô-men M9 và lệnh LKA đồng bộ.")
    else:
        intervention = go.Figure()
        intervention.add_scatter(x=t, y=np.where(np.isfinite(override), override, -1),
                                 name="Override estimate", line=dict(shape="hv", color="#e0b44c"))
        if "override_ref" in refs:
            ref = refs["override_ref"]
            intervention.add_scatter(x=t, y=np.where(np.isin(ref, (0, 1)), ref, np.nan),
                                     name="Scheduled intervention", line=dict(shape="hv", dash="dash"))
        intervention.update_layout(**figures._titled("Override · người lái tác động ngược lệnh giữ làn"),
                                   xaxis_title="Time (s)")
        intervention.update_yaxes(range=[-1.2,1.2], tickvals=[-1,0,1], ticktext=["Unknown","OFF","ON"])
    return [torque, recorded, hands, intervention]


# Team target for T_driver RMSE (Nm). The PRD only says "report only".
T_DRIVER_RMSE_TARGET = 0.5


def rows(run, refs):
    """Tab (e) table: one T_driver row. Only scored when the log carries a reference."""
    torque = run["T_driver"]
    reference = refs.get("T_driver_ref", np.full_like(torque, np.nan))
    valid = np.isfinite(torque)
    paired = valid & np.isfinite(reference)
    rmse = float(np.sqrt(np.mean((torque[paired] - reference[paired]) ** 2))) if paired.any() else None
    status = "" if rmse is None else ("Pass" if rmse <= T_DRIVER_RMSE_TARGET else "Fail")
    return [{"Parameter": "T_driver", "Coverage %": f"{100 * valid.mean():.1f}" if valid.size else "0.0",
             "RMSE": f"{rmse:.4g}" if rmse is not None else "—", "Unit": "Nm",
             "Target": f"≤ {T_DRIVER_RMSE_TARGET:g}", "Status": status}]


def notice(run):
    if not run["driver_results"]:
        return f"No T_driver. Unavailable · {run['driver_reason']}. Hands-on is Unknown."
    unavailable = Counter(_unavailable(p) for p in run["driver_results"] if not p.valid)
    notes = [run["driver_classifier"]] if run.get("driver_classifier") else []
    notes.extend(f"{reason} · {count} samples" for reason, count in unavailable.items())
    return ". ".join(notes)
