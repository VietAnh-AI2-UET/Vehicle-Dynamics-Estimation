"""Plotly figures. Pure: data in, figure out."""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

# Shared look: dark, transparent, so the panel colour shows through.
_LOOK = dict(template="plotly_dark", paper_bgcolor="rgba(0,0,0,0)", plot_bgcolor="rgba(0,0,0,0)",
             margin=dict(l=50, r=20, t=30, b=40), legend=dict(orientation="h", y=1.08))


def _titled(text: str) -> dict:
    """``_LOOK`` for a figure with a title: title at the top, legend just above the plot, no overlap."""
    return _LOOK | dict(margin=dict(l=50, r=20, t=80, b=40),
                        legend=dict(orientation="h", y=1.01, yanchor="bottom"),
                        title=dict(text=text, y=0.98, yanchor="top", font=dict(size=13)))


def empty(message: str = "Run to see results") -> go.Figure:
    """A blank figure with a centred message.

    Args:
        message: Text to show.

    Returns:
        The figure.
    """
    fig = go.Figure()
    fig.add_annotation(text=message, showarrow=False, font=dict(color="#94a1ae"))
    fig.update_layout(**_LOOK, xaxis=dict(visible=False), yaxis=dict(visible=False))
    return fig


def traces(t: np.ndarray, series: dict[str, tuple], segments: np.ndarray | None = None,
           max_points: int = 3000, ref_label: str = "Reference", first_fit: float | None = None) -> go.Figure:
    """Online parameters over time, one row each, with the reference as a dashed line.

    Args:
        t: Time in s.
        series: Row title → ``(values, reference or None)`` or ``(values, line or None, line label)``
            when the dashed line of that row means something else (e.g. a threshold).
        segments: Segment index per sample; boundaries are drawn as dotted lines. None = no lines.
        max_points: Thin the lines to about this many points (plot speed only).
        ref_label: Legend name of the dashed line, e.g. ``"ISO prior"``.
        first_fit: Time of the first fit: a vertical line there, and the stretch before it shaded as
            "collecting points". None = not drawn.

    Returns:
        The figure.
    """
    step = max(1, len(t) // max_points)
    fig = make_subplots(rows=len(series), cols=1, shared_xaxes=True, subplot_titles=list(series),
                        vertical_spacing=0.06)
    shown = set()
    for i, (label, row) in enumerate(series.items(), start=1):
        values, ref, line_label = (*row, ref_label) if len(row) == 2 else row
        own = len(row) == 3  # this row's line is not the shared reference (own colour, own legend entry)
        fig.add_trace(go.Scatter(x=t[::step], y=values[::step], name="Online" if not own else label.split(" (")[0],
                                 line=dict(color="#2bb3a8" if not own else "#94a1ae"),
                                 showlegend=(i == 1) or own), row=i, col=1)
        if ref is not None:
            fig.add_trace(go.Scatter(x=[t[0], t[-1]], y=[ref, ref], name=line_label,
                                     line=dict(color="#dfe5eb" if not own else "#e0b44c", dash="dash"),
                                     showlegend=line_label not in shown), row=i, col=1)
            shown.add(line_label)
    if segments is not None and len(segments):
        for k in np.flatnonzero(np.diff(segments) != 0) + 1:
            fig.add_vline(x=float(t[k]), line=dict(color="#94a1ae", dash="dot", width=1))
    if first_fit is not None and first_fit > t[0]:
        fig.add_vrect(x0=float(t[0]), x1=first_fit, fillcolor="#94a1ae", opacity=0.08, line_width=0)
        fig.add_vline(x=first_fit, line=dict(color="#e0b44c", width=1.5))
        # Labels at the bottom edge, inside the plot, clear of the legend and the row titles.
        fig.add_annotation(x=(float(t[0]) + first_fit) / 2, y=0.0, yref="paper", yanchor="bottom", showarrow=False,
                           text="collecting points, no fit yet", font=dict(size=11, color="#94a1ae"))
        fig.add_annotation(x=first_fit, y=0.0, yref="paper", yanchor="bottom", xanchor="left", showarrow=False,
                           text=f" first fit {first_fit:.0f} s", font=dict(size=11, color="#e0b44c"))
    fig.update_layout(**_LOOK, height=max(360, 190 * len(series)))
    fig.update_layout(margin=dict(l=50, r=20, t=70, b=40))  # room for the legend above the first row title
    fig.update_xaxes(title_text="Drive time (s)", row=len(series), col=1)
    return fig


def torque_cloud(a_lat: np.ndarray, u: np.ndarray, lines: dict[str, float | None], max_points: int = 6000) -> go.Figure:
    """Tab (d): accepted points (lateral acceleration, normalised torque) and fitted lines ``u = a / K_lat``.

    Args:
        a_lat: Lateral acceleration in m/s².
        u: Normalised torque.
        lines: Legend label → ``K_lat`` (None or non-finite = not drawn).
        max_points: Thin the cloud to about this many points.

    Returns:
        The figure, or ``empty`` without points.
    """
    if len(a_lat) == 0:
        return empty("No accepted points: every sample failed a gate")
    step = max(1, len(a_lat) // max_points)
    fig = go.Figure(go.Scatter(x=a_lat[::step], y=u[::step], mode="markers", name="Accepted points",
                               marker=dict(size=3, opacity=0.35, color="#2bb3a8")))
    a = np.array([np.min(a_lat), np.max(a_lat)])
    for (label, K), color in zip(lines.items(), ("#ec6a6a", "#dfe5eb")):
        if K is not None and np.isfinite(K) and K != 0:
            fig.add_trace(go.Scatter(x=a, y=a / K, mode="lines", name=f"{label}: K_lat = {K:.3g}",
                                     line=dict(color=color, dash="solid" if color == "#ec6a6a" else "dash")))
    fig.update_layout(**_LOOK, height=420, xaxis_title="a_lat (m/s²)", yaxis_title="u = torque / t_max")
    return fig


def output_error(
    t: np.ndarray, predicted: dict[str, np.ndarray], gt: dict[str, np.ndarray | None]
) -> go.Figure:
    """Model on ego inputs vs gt, one line pair per signal, plus the error.

    One row per signal, shared time axis.

    Args:
        t: Time in s.
        predicted: Signal label → model output.
        gt: Signal label → gt values, or None when no gt log was given.

    Returns:
        The figure. Without gt, only the predicted lines.
    """
    fig = make_subplots(rows=len(predicted), cols=1, shared_xaxes=True, subplot_titles=list(predicted))
    for i, (label, values) in enumerate(predicted.items(), start=1):
        fig.add_trace(go.Scatter(x=t, y=values, name="Predicted", line=dict(color="#2bb3a8"),
                                 showlegend=i == 1), row=i, col=1)
        ref = gt.get(label)
        if ref is not None:
            fig.add_trace(go.Scatter(x=t, y=ref, name="gt", line=dict(color="#dfe5eb", dash="dash"),
                                     showlegend=i == 1), row=i, col=1)
            fig.add_trace(go.Scatter(x=t, y=values - ref, name="Error", line=dict(color="#ec6a6a"),
                                     showlegend=i == 1), row=i, col=1)
    fig.update_layout(**_LOOK)
    fig.update_xaxes(title_text="Time (s)", row=len(predicted), col=1)
    return fig


def estimate_vs_ref(t: np.ndarray, estimate: np.ndarray, ref: np.ndarray | None, title: str) -> go.Figure:
    """Online estimate over time, with the reference dashed when there is one.

    Gaps (NaN) are frames where the estimate is not valid.

    Args:
        t: Time in s.
        estimate: Estimate, NaN where not valid.
        ref: Reference on the same times, or None.
        title: Plot title with unit, e.g. ``"β (°)"``.

    Returns:
        The figure.
    """
    fig = go.Figure(go.Scatter(x=t, y=estimate, name="Estimate", line=dict(color="#2bb3a8")))
    if ref is not None:
        fig.add_trace(go.Scatter(x=t, y=ref, name="Reference", line=dict(color="#dfe5eb", dash="dash")))
    fig.update_layout(**_titled(title), xaxis_title="Time (s)")
    values = np.concatenate([estimate, ref if ref is not None else []]).astype(float)
    values = values[np.isfinite(values)]
    if values.size:
        # Flat lines (e.g. no RLS update) would otherwise zoom to float noise like 2.1412251318.
        low, high = values.min(), values.max()
        middle, pad = (low + high) / 2, 0.05 * max(abs(low), abs(high), 1e-12)
        if high - low < pad:
            fig.update_yaxes(range=[middle - pad, middle + pad])
    return fig


def flag_strip(t: np.ndarray, flag: np.ndarray, title: str) -> go.Figure:
    """A 0/1 flag over time (gate open, hands-on). NaN = unknown, drawn as a gap.

    Args:
        t: Time in s.
        flag: 1, 0 or NaN per frame.
        title: e.g. ``"Gate open"``.

    Returns:
        The figure.
    """
    fig = go.Figure(go.Scatter(x=t, y=flag, name=title, line=dict(color="#e0b44c", shape="hv"),
                               fill="tozeroy"))
    fig.update_layout(**_titled(title + " (gap = unknown)"),
                      yaxis=dict(range=[-0.1, 1.1], tickvals=[0, 1]), xaxis_title="Time (s)")
    return fig


def overlay(t: np.ndarray, signals: dict[str, np.ndarray | None], title: str, note: str = "") -> go.Figure:
    """Measured signals over time, one line each. Missing or all-NaN signals are skipped.

    Args:
        t: Time in s.
        signals: Label → values, or None.
        title: Plot title with unit.
        note: Small text under the title, e.g. the "ECU baseline, not reference" label (FR-U10).

    Returns:
        The figure, or ``empty`` when no signal has data.
    """
    shown = {k: v for k, v in signals.items() if v is not None and not np.isnan(v).all()}
    if not shown:
        return empty(f"{title}: no data in log")
    fig = go.Figure([go.Scatter(x=t, y=v, name=k) for k, v in shown.items()])
    text = title + (f"<br><sup>{note}</sup>" if note else "")
    fig.update_layout(**_titled(text), xaxis_title="Time (s)")
    return fig
