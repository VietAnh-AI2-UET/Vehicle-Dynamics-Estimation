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
    recorded = figures.overlay(ego["t"], {key: ego[key] for key in ("T_sens", "T_EPS", "T_driver_ecu")},
                               "Ego steering torque (Nm)", note="T_driver_ecu is the ECU baseline")

    flags = run["hands_on"]
    hands = go.Figure(go.Scatter(x=t, y=np.where(np.isfinite(flags), flags, -1), name="Hands-on estimate",
                                line=dict(color="#e0b44c", shape="hv")))
    if "hands_on_ref" in refs:
        ref = refs["hands_on_ref"]
        hands.add_scatter(x=t, y=np.where(np.isin(ref, (0, 1)), ref, np.nan), name="hands_on_ref",
                          line=dict(color="#dfe5eb", dash="dash", shape="hv"))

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
    return [torque, recorded, hands]


def rows(run, refs):
    torque = run["T_driver"]
    reference = refs.get("T_driver_ref", np.full_like(torque, np.nan))
    valid = np.isfinite(torque)
    paired = valid & np.isfinite(reference)
    rmse = float(np.sqrt(np.mean((torque[paired] - reference[paired]) ** 2))) if paired.any() else None
    hands = run["hands_on"]
    off_reference = refs.get("hands_on_ref", np.full_like(hands, np.nan)) == 0
    false_on = int(np.count_nonzero(off_reference & (hands == 1)))
    off_count = int(off_reference.sum())
    can_score_off = (off_reference & np.isfinite(hands)).any()
    count = len(torque)
    return [
        tables.metric_row("T_driver RMSE (Nm)", rmse, f"{paired.sum()} paired samples", None,
                          "Reference" if paired.any() else None),
        tables.info_row("Torque coverage", f"{100 * valid.mean():.2f}% ({valid.sum()}/{count})"),
        tables.info_row("Hands-on coverage", f"{100 * np.isfinite(hands).mean():.2f}% "
                        f"({np.isfinite(hands).sum()}/{count})"),
        tables.info_row("False hands-on rate", f"{100 * false_on / off_count:.2f}% "
                        f"({false_on}/{off_count} reference hands-off samples)" if can_score_off else "Not evaluable"),
    ]


def notice(run):
    if not run["driver_results"]:
        return f"No T_driver. Unavailable · {run['driver_reason']}. Hands-on is Unknown."
    unavailable = Counter(_unavailable(p) for p in run["driver_results"] if not p.valid)
    return ". ".join(f"{reason} · {count} samples" for reason, count in unavailable.items())
