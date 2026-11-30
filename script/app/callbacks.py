"""What happens on Run. ``run_a`` / ``run_d`` / ``run_closed_loop`` / ``online.run_online`` pass data between modules.

They are plain functions, so tests call them without a browser.
"""

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import plotly.graph_objects as go
from dash import MATCH, Dash, Input, Output, State, html

from script.estimators.EPS import inputs as eps_inputs
from script.estimators.EPS.run import identify as identify_eps
from script.estimators.nominal import inputs as nominal_inputs
from script.estimators.nominal.run import identify as identify_nominal

from . import figures, layout, online, presets, simulator_run, tables, uploads
from .uploads import Upload


@dataclass
class TabOutput:
    """Everything one Run puts on a panel.

    Attributes:
        figures: Plots, in panel order.
        rows: Parameter table rows.
        notice: Yellow notice, e.g. no ``T_req``. Empty = hidden.
        error: Red error that blocked the run. Empty = none.
        nominal: Run (a) only: nominal set for Sidebar O (``online.nominal_from_result``).
    """

    figures: list[go.Figure] = field(default_factory=list)
    rows: list[dict] = field(default_factory=list)
    notice: str = ""
    error: str = ""
    nominal: dict | None = None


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

    nominal = online.nominal_from_result(result)
    first = next(iter(result.predictions.values()), None)
    if first is None:
        return TabOutput(
            figures=[figures.circle_fit(result.circle), figures.empty("No prediction: Cf0, Cr0 or Iz missing")],
            rows=tables.nominal_rows(result, ref), nominal=nominal,
        )
    gt = logs[first.name].gt
    predicted = {"r": first.r, "vy": first.vy, "a_y": first.a_y}
    measured = {"r": _gt(gt, "gt_yaw_rate"), "vy": _gt(gt, "gt_vy"), "a_y": _gt(gt, "gt_ay")}
    return TabOutput(
        figures=[figures.circle_fit(result.circle), figures.output_error(first.t, predicted, measured)],
        rows=tables.nominal_rows(result, ref) + [
            tables.output_error_row(f"{k} predicted vs gt ({first.name})", predicted[k], measured[k]) for k in predicted
        ],
        nominal=nominal,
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


def run_closed_loop(upload: Upload) -> TabOutput:
    """Tab (e), closed loop: plots of the simulator closed-loop file (FR-S6, AC-10).

    Args:
        upload: ``<scenario>-closed-loop.csv`` upload, or None.

    Returns:
        Two figures (torques, lane offset), or only ``error``.
    """
    try:
        with tempfile.TemporaryDirectory() as tmp:
            data = uploads.read_closed_loop(uploads.to_path(upload, Path(tmp)))
    except ValueError as err:
        return TabOutput(error=str(err))
    t = data["t"]
    return TabOutput(figures=[
        figures.overlay(t, {"T_driver_model": data["T_driver_model"], "T_EPS": data["T_EPS"]}, "Torque (Nm)"),
        figures.overlay(t, {"lateral_offset": data["lateral_offset"]}, "Lateral offset, left + (m)"),
    ])


def _gt(gt: dict | None, column: str):
    """One gt column, or None when there is no gt log or no such column.

    Args:
        gt: Cleaned gt table, or None.
        column: Code name, e.g. ``"gt_vy"``.

    Returns:
        The values, or None.
    """
    return gt.get(column) if gt else None


# Plots per online panel, in ``layout.online_view`` order.
ONLINE_PLOTS: dict[str, int] = {"b": 4, "c": 4, "e": 4}


def register(app: Dash, *, state_replay_url: str | None = None, run_demo=False) -> None:
    """Wires the tab switch and the Run buttons: (a) → ``run_a``, (d) → ``run_d``, O → ``run_online``.

    Args:
        app: The Dash app.
    """
    a_keys = [layout.upload_id("a", k, kind) for k, _ in layout.A_LOGS for kind in ("ego", "gt")]
    a_keys += [layout.upload_id("a", "measured", "file"), layout.upload_id("a", "reference", "file")]
    d_keys = [layout.upload_id("d", k, kind) for k, _ in layout.D_LOGS for kind in ("ego", "gt")]
    d_keys += [layout.upload_id("d", "reference", "file")]
    o_keys = [layout.upload_id("o", k, "file") for k, _, _ in layout.O_FILES]
    o_keys += [layout.upload_id("o", "nominal", "file")]
    hidden, shown = {"display": "none"}, {}

    if state_replay_url:
        @app.callback(Output("b-state-replay-frame", "children"), Output("b-state-replay", "children"),
                      Output("b-state-replay", "aria-expanded"), Input("b-state-replay", "n_clicks"),
                      prevent_initial_call=True)
        def show_state_replay(clicks):
            if clicks % 2 == 0:
                return None, "Mở bản phát lại", "false"
            frame = html.Iframe(src=state_replay_url, title="Phát lại phần B", sandbox="allow-scripts",
                                style={"width": "100%", "height": "1100px", "border": "0"})
            return frame, "Đóng bản phát lại", "true"

    for tab, keys in (("a", a_keys), ("d", d_keys)):
        _register_autoload(app, tab, keys)

    @app.callback(Output("sim-status", "children"), Input("sim-run", "n_clicks"), prevent_initial_call=True)
    def on_run_simulator(_):
        summary = simulator_run.run_all()
        lines = simulator_run.summary_lines(summary)
        return [html.P(lines[0])] + [html.P(line, className="error") for line in lines[1:]]

    @app.callback(Output("online", "style"), *[Output(f"panel-{t}", "style") for t in layout.ONLINE_TABS],
                  Input("tabs", "value"))
    def show_online(tab):
        return (shown if tab in layout.ONLINE_TABS else hidden,
                *[shown if tab == t else hidden for t in layout.ONLINE_TABS])

    @app.callback(Output("o-mode-summary", "children"), Input("o-backend", "value"), Input("o-imu-rate", "value"))
    def show_estimator_mode(backend, imu_rate):
        label = layout.ONLINE_BACKENDS[backend]
        return label if backend == "legacy" else f"{label} · {imu_rate} Hz"

    @app.callback(Output("o-start", "children"), Input("a-nominal", "data"),
                  Input({"type": "upload", "index": "o-nominal-file"}, "filename"))
    def show_start(from_a, override):
        return start_line(from_a, override)

    @app.callback(
        Output({"type": "upload-name", "index": MATCH}, "children"),
        Input({"type": "upload", "index": MATCH}, "filename"),
        prevent_initial_call=True,
    )
    def show_file_name(filename):
        return filename or "Choose csv…"

    @app.callback(*[Output(tid,'disabled') for tid,_,_ in layout.O_THRESHOLDS],Input('o-backend','value'))
    def lock_simulation_thresholds(backend):
        return tuple(backend != 'legacy' and tid.startswith('o-gate-') for tid, _, _ in layout.O_THRESHOLDS)

    @app.callback(*_outputs("a", 2), Output("a-nominal", "data"), Input("a-run", "n_clicks"), *_states(a_keys), prevent_initial_call=True)
    def on_run_a(_, *values):
        up = _collect(a_keys, values)
        pairs = {k: (up[f"a-{k}-ego"], up[f"a-{k}-gt"]) for k, _ in layout.A_LOGS}
        out = run_a(pairs, up["a-measured-file"], up["a-reference-file"])
        return (*_show(out, 2), out.nominal)

    @app.callback(*_outputs("d", 1), Input("d-run", "n_clicks"), *_states(d_keys), prevent_initial_call=True)
    def on_run_d(_, *values):
        up = _collect(d_keys, values)
        pairs = {k: (up[f"d-{k}-ego"], up[f"d-{k}-gt"]) for k, _ in layout.D_LOGS}
        return _show(run_d(pairs, up["d-reference-file"]), 1)

    closed = {"type": "upload", "index": layout.upload_id("e", "closed", "file")}

    @app.callback(Output("e-closed-plot-0", "figure"), Output("e-closed-plot-1", "figure"),
                  Output("e-closed-error", "children"), Input("e-closed-run", "n_clicks"),
                  State(closed, "contents"), State(closed, "filename"), prevent_initial_call=True)
    def on_run_closed_loop(_, contents, filename):
        out = run_closed_loop((contents, filename) if contents else None)
        plots = out.figures or [figures.empty("Run blocked, see the error above")] * 2
        return (*plots, out.error)

    @app.callback(*[o for t, n in ONLINE_PLOTS.items() for o in _outputs(t, n)], Input("o-run", "n_clicks"),
                  *_states(o_keys), State("a-nominal", "data"),
                  State('o-backend','value'),State('o-imu-rate','value'),
                  *[State(tid, "value") for tid, _, _ in layout.O_THRESHOLDS], prevent_initial_call=not run_demo)
    def on_run_online(_, *values):
        n = 2 * len(o_keys)
        up = _collect(o_keys, values[:n])
        from_a, backend, imu_rate = values[n:n+3]
        handwheel = up["o-handwheel-file"]
        limits = [
            value if backend == "legacy" or (handwheel and not key.startswith("o-gate-")) else default
            for (key, _, default), value in zip(layout.O_THRESHOLDS, values[n+3:])
        ]
        try:
            thresholds = online.Thresholds(*(float(v) for v in limits))
        except (TypeError, ValueError):
            thresholds = None
        if thresholds is None:
            out = online.OnlineOutput(error="every threshold needs a number")
        else:
            out = online.run_online(up["o-ego-file"], up["o-gt-file"], up["o-truth-file"], up["o-reference-file"],
                                    up["o-measured-file"], up["o-nominal-file"], from_a, thresholds,
                                    backend=backend, imu_rate_hz=imu_rate, tilt=up["o-tilt-file"],
                                    handwheel=handwheel)
        return tuple(v for t, n_plots in ONLINE_PLOTS.items()
                     for v in _show(out.tabs.get(t) or TabOutput(error=out.error), n_plots,
                                    STATE_COLUMNS if t == "b" else None))


def start_line(from_a: dict | None, override: str | None) -> str:
    """Sidebar O: where the nominal start values come from (FR-U4). Override wins.

    Args:
        from_a: Nominal set from the last Run (a), or None.
        override: File name of the nominal-set override, or None.

    Returns:
        One line of text.
    """
    if override:
        return f"Vehicle nominal: override ({override})"
    if from_a:
        return f"Vehicle nominal: from (a), Cf0 = {from_a['Cf0']:.4g}, Cr0 = {from_a['Cr0']:.4g}"
    return "Vehicle nominal: not run, upload a nominal set below"


def _outputs(tab: str, n_plots: int) -> list[Output]:
    """Plots, table, notice, error of one panel, in ``_show`` order."""
    plots = [Output(f"{tab}-plot-{i}", "figure") for i in range(n_plots)]
    return plots + [Output(f"{tab}-table", "children"), Output(f"{tab}-notice", "children"),
                    Output(f"{tab}-error", "children")]


def _register_autoload(app: Dash, tab: str, keys: list[str]) -> None:
    """ "Load test files" of tab (a) or (d): fills each upload box with its fixed simulator file."""
    ids = [{"type": "upload", "index": k} for k in keys]

    @app.callback(*[Output(i, "contents") for i in ids], *[Output(i, "filename") for i in ids],
                  Output(f"{tab}-autoload-status", "children"),
                  Input(f"{tab}-autoload", "n_clicks"), prevent_initial_call=True)
    def autoload(_):
        found, missing = presets.load(tab)
        values = [found.get(k) for k in keys]
        status = f"Loaded {len(found)} files from data/sim."
        if missing:
            status += " Missing: " + ", ".join(p.name for p in missing) + '. Press "Run simulator" first.'
        return (*[v[0] if v else None for v in values], *[v[1] if v else None for v in values], status)


def _states(keys: list[str]) -> list[State]:
    """Contents of every upload, then every file name, in ``keys`` order."""
    ids = [{"type": "upload", "index": k} for k in keys]
    return [State(i, "contents") for i in ids] + [State(i, "filename") for i in ids]


def _collect(keys: list[str], values: tuple) -> dict[str, Upload]:
    """Callback values → upload key → ``(contents, filename)`` or None."""
    contents, names = values[: len(keys)], values[len(keys):]
    return {k: (c, n) if c else None for k, c, n in zip(keys, contents, names)}


# Tab (b) shows only these columns; the rows keep the rest for tests and diagnostics.
STATE_COLUMNS = ("Parameter", "Estimate", "Method", "Coverage %", "RMSE", "Unit", "Target", "Status")


def _show(out: TabOutput, n_plots: int, columns: tuple[str, ...] | None = None) -> tuple:
    """``TabOutput`` → callback return values. A blocked run clears the plots."""
    plots = out.figures or [figures.empty("Run blocked, see the error above") for _ in range(n_plots)]
    return (*plots, layout.table(out.rows, columns), out.notice, out.error)
