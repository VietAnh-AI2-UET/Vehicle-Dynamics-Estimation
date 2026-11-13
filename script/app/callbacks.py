"""What happens on Run. ``run_a`` / ``run_d`` pass data between modules and compute nothing.

They are plain functions, so tests call them without a browser.
"""

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import plotly.graph_objects as go
from dash import MATCH, Dash, Input, Output, State

from script.estimators.EPS import inputs as eps_inputs
from script.estimators.EPS.run import identify as identify_eps
from script.estimators.nominal import inputs as nominal_inputs
from script.estimators.nominal.run import identify as identify_nominal

from . import figures, layout, tables, uploads
from .uploads import Upload


@dataclass
class TabOutput:
    """Everything one Run puts on a panel.

    Attributes:
        figures: Plots, in panel order.
        rows: Parameter table rows.
        notice: Yellow notice, e.g. no ``T_req``. Empty = hidden.
        error: Red error that blocked the run. Empty = none.
    """

    figures: list[go.Figure] = field(default_factory=list)
    rows: list[dict] = field(default_factory=list)
    notice: str = ""
    error: str = ""


def run_a(pairs: dict[str, tuple[Upload, Upload]], measured: Upload, reference: Upload) -> TabOutput:
    """Run (a): M12 on each pair, nominal identification, plots, table.

    Args:
        pairs: Manoeuvre key → (ego upload, gt upload).
        measured: Measured parameters upload (required).
        reference: Reference parameters upload, or None.

    Returns:
        Panel A content, or only ``error`` when the run is blocked.
    """
    try:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            logs = {k: uploads.load_pair(ego, gt, folder) for k, (ego, gt) in pairs.items()}
            logs = {k: log for k, log in logs.items() if log is not None}
            if measured is None:
                raise ValueError("measured parameters file is required")
            result = identify_nominal(
                nominal_inputs.load_measured(uploads.to_path(measured, folder)),
                **{k: nominal_inputs.from_table(log.ego, k) for k, log in logs.items()},
            )
            ref = uploads.read_parameters(uploads.to_path(reference, folder))
    except ValueError as err:
        return TabOutput(error=str(err))

    first = next(iter(result.predictions.values()), None)
    if first is None:
        return TabOutput(
            figures=[figures.circle_fit(result.circle), figures.empty("No prediction: Cf0, Cr0 or Iz missing")],
            rows=tables.nominal_rows(result, ref),
        )
    gt = logs[first.name].gt
    predicted = {"r": first.r, "vy": first.vy, "a_y": first.a_y}
    measured = {"r": _gt(gt, "gt_yaw_rate"), "vy": _gt(gt, "gt_vy"), "a_y": _gt(gt, "gt_ay")}
    return TabOutput(
        figures=[figures.circle_fit(result.circle), figures.output_error(first.t, predicted, measured)],
        rows=tables.nominal_rows(result, ref) + [
            tables.output_error_row(f"{k} predicted vs gt ({first.name})", predicted[k], measured[k]) for k in predicted
        ],
    )


def run_d(pairs: dict[str, tuple[Upload, Upload]], reference: Upload) -> TabOutput:
    """Run (d): M12 on each pair, EPS identification, plot, table, ``T_req`` notice.

    Args:
        pairs: Manoeuvre key → (ego upload, gt upload).
        reference: Reference parameters upload, or None.

    Returns:
        Panel D content, or only ``error`` when the run is blocked.
    """
    try:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            logs = {k: uploads.load_pair(ego, gt, folder) for k, (ego, gt) in pairs.items()}
            logs = {k: log for k, log in logs.items() if log is not None}
            result = identify_eps(**{k: eps_inputs.from_table(log.ego, k) for k, log in logs.items()})
            ref = uploads.read_parameters(uploads.to_path(reference, folder))
    except ValueError as err:
        return TabOutput(error=str(err))

    shown = result.predictions.get("sweep") or next(iter(result.predictions.values()))
    robot_angle = _gt(logs[shown.name].gt, "gt_robot_angle")
    return TabOutput(
        figures=[figures.output_error(shown.t, {"delta_sw": shown.delta_sw}, {"delta_sw": robot_angle})],
        rows=tables.eps_rows(result, ref) + [
            tables.output_error_row(f"delta_sw predicted vs gt robot angle ({shown.name})", shown.delta_sw, robot_angle)
        ],
        notice="" if result.input_signal == "T_req" else
        "No T_req in log: τ_d covers motor torque → angle only; controller latency can't be identified.",
    )


def _gt(gt: dict | None, column: str):
    """One gt column, or None when there is no gt log or no such column.

    Args:
        gt: Cleaned gt table, or None.
        column: Code name, e.g. ``"gt_vy"``.

    Returns:
        The values, or None.
    """
    return gt.get(column) if gt else None


def register(app: Dash) -> None:
    """Wires the Run buttons of tabs (a) and (d) to ``run_a`` / ``run_d``.

    Args:
        app: The Dash app.
    """
    a_keys = [layout.upload_id("a", k, kind) for k, _ in layout.A_LOGS for kind in ("ego", "gt")]
    a_keys += [layout.upload_id("a", "measured", "file"), layout.upload_id("a", "reference", "file")]
    d_keys = [layout.upload_id("d", k, kind) for k, _ in layout.D_LOGS for kind in ("ego", "gt")]
    d_keys += [layout.upload_id("d", "reference", "file")]

    @app.callback(
        Output({"type": "upload-name", "index": MATCH}, "children"),
        Input({"type": "upload", "index": MATCH}, "filename"),
        prevent_initial_call=True,
    )
    def show_file_name(filename):
        return filename or "Choose csv…"

    @app.callback(*_outputs("a", 2), Input("a-run", "n_clicks"), *_states(a_keys), prevent_initial_call=True)
    def on_run_a(_, *values):
        up = _collect(a_keys, values)
        pairs = {k: (up[f"a-{k}-ego"], up[f"a-{k}-gt"]) for k, _ in layout.A_LOGS}
        return _show(run_a(pairs, up["a-measured-file"], up["a-reference-file"]), 2)

    @app.callback(*_outputs("d", 1), Input("d-run", "n_clicks"), *_states(d_keys), prevent_initial_call=True)
    def on_run_d(_, *values):
        up = _collect(d_keys, values)
        pairs = {k: (up[f"d-{k}-ego"], up[f"d-{k}-gt"]) for k, _ in layout.D_LOGS}
        return _show(run_d(pairs, up["d-reference-file"]), 1)


def _outputs(tab: str, n_plots: int) -> list[Output]:
    """Plots, table, notice, error of one panel, in ``_show`` order."""
    plots = [Output(f"{tab}-plot-{i}", "figure") for i in range(n_plots)]
    return plots + [Output(f"{tab}-table", "children"), Output(f"{tab}-notice", "children"),
                    Output(f"{tab}-error", "children")]


def _states(keys: list[str]) -> list[State]:
    """Contents of every upload, then every file name, in ``keys`` order."""
    ids = [{"type": "upload", "index": k} for k in keys]
    return [State(i, "contents") for i in ids] + [State(i, "filename") for i in ids]


def _collect(keys: list[str], values: tuple) -> dict[str, Upload]:
    """Callback values → upload key → ``(contents, filename)`` or None."""
    contents, names = values[: len(keys)], values[len(keys):]
    return {k: (c, n) if c else None for k, c, n in zip(keys, contents, names)}


def _show(out: TabOutput, n_plots: int) -> tuple:
    """``TabOutput`` → callback return values. A blocked run clears the plots."""
    plots = out.figures or [figures.empty("Run blocked, see the error above") for _ in range(n_plots)]
    return (*plots, layout.table(out.rows), out.notice, out.error)
