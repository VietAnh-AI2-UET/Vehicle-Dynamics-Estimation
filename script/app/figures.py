"""Plotly figures. Pure: data in, figure out."""

import numpy as np
import plotly.graph_objects as go
from plotly.subplots import make_subplots

from script.estimators.nominal.circle import CircleResult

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


def circle_fit(fit: CircleResult | None) -> go.Figure:
    """Tab (a): steady-state samples ``δ`` vs ``a_y`` and the fit line that gives ``K_us``.

    Args:
        fit: Circle fit, or None when no circle log was given.

    Returns:
        The figure, or ``empty`` when ``fit`` is None.
    """
    if fit is None:
        return empty("No circle log: no K_us fit")
    a_y = np.array([fit.a_y.min(), fit.a_y.max()])
    fig = go.Figure([
        go.Scatter(x=fit.a_y, y=fit.delta, mode="markers", name="Samples", marker=dict(size=3, opacity=0.5)),
        go.Scatter(x=a_y, y=fit.intercept + fit.K_us * a_y, mode="lines", name=f"Fit, K_us = {fit.K_us:.4g}"),
    ])
    fig.update_layout(**_LOOK, xaxis_title="a_y (m/s²)", yaxis_title="δ (rad)")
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
