"""What happens on Run. ``run_a`` / ``run_d`` / ``run_closed_loop`` / ``online.run_online`` pass data between modules.

Tabs (a) and (d) run the online estimators (``script/estimators/online``); the offline
ISO identification modules stay in the repo but are no longer on the page.

They are plain functions, so tests call them without a browser.
"""

import tempfile
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import plotly.graph_objects as go
from dash import MATCH, Dash, Input, Output, State, html, no_update

from script.estimators.online.EPS import inputs as eps_inputs
from script.estimators.online.EPS import run as eps_run
from script.estimators.online.EPS.config import EpsOnlineConfig
from script.estimators.online.EPS.learner import LatPrior
from script.estimators.online.evaluate.scoring import eps_reference
from script.estimators.online.nominal import inputs as nominal_inputs
from script.estimators.online.nominal import run as nominal_run
from script.estimators.online.nominal.config import NominalOnlineConfig
from script.estimators.online.nominal.prior import build_prior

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
        nominal: Run (a) only: learned ``Cf``, ``Cr`` and ``Iz`` as start values for Sidebar O.
    """

    figures: list[go.Figure] = field(default_factory=list)
    rows: list[dict] = field(default_factory=list)
    notice: str = ""
    error: str = ""
    nominal: dict | None = None


def run_a(segments: list[Upload], measured: Upload, nominal: Upload, reference: Upload,
          Cf0: float | None = None, Cr0: float | None = None, k_tbar: float | None = 0.0,
          repeat: float | None = 1) -> TabOutput:
    """Run (a), online: M12 on each drive segment, EKF over the drive, plots, table.

    Args:
        segments: Ego uploads in drive order (None entries are skipped).
        measured: Measured parameters upload (required).
        nominal: Nominal-set upload with ``Cf0``, ``Cr0`` (optional ``Iz``), or None.
        reference: Reference parameters upload, or None (scoring only).
        Cf0: Front stiffness prior typed by hand, or None. Wins over the file.
        Cr0: Rear stiffness prior typed by hand, or None.
        k_tbar: Torsion-bar stiffness for the twist correction, 0 or None = off.
        repeat: Feed the segments this many times in a row (learned values carry over), None = 1.

    Returns:
        Panel A content, or only ``error`` when the run is blocked. ``nominal`` holds the
        learned ``Cf``, ``Cr`` (and ``Iz``) as start values for Sidebar O.
    """
    try:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            if measured is None:
                raise ValueError("measured parameters file is required")
            logs = _segment_tables(segments, folder)
            if not logs:
                raise ValueError("no drive segment: upload at least one ego log")
            times = _number(repeat)
            times = 1 if times is None else times
            if times < 1 or times != int(times):
                raise ValueError("repeat must be a whole number, 1 or more")
            logs = logs * int(times)
            measured_params = nominal_inputs.load_measured(uploads.to_path(measured, folder))
            nominal_set = nominal_inputs.load_nominal_set(uploads.to_path(nominal, folder)) if nominal else None
            prior = build_prior(measured_params, nominal_set, _number(Cf0), _number(Cr0))
            config = NominalOnlineConfig(k_tbar=_number(k_tbar) or 0.0)
            result = nominal_run.identify(measured_params, prior, [nominal_inputs.from_table(t, n) for n, t in logs],
                                          config)
            ref = uploads.read_parameters(uploads.to_path(reference, folder))
    except ValueError as err:
        return TabOutput(error=str(err))

    c, s = result.trace.columns, result.summary
    # The filter learns k, i_s, delta_off; Cf = k·Cf0 and Cr = k·Cr0 follow from k, so only k is plotted.
    # Reference k = reference Cf0 / prior Cf0 (exact only when the prior has the right front/rear ratio).
    # i_s and delta_off references come from the reference file's steering_ratio and delta_off rows.
    ref_cf = ref.get("Cf0", ref.get("Cf"))
    k_ref = ref_cf / result.prior.Cf0 if ref_cf else None
    d_ref = ref.get("delta_off")
    params = figures.traces(c["t"], {
        "k (grip scale: Cf = k·Cf0, Cr = k·Cr0)": (c["k"], k_ref),
        "i_s (steering ratio)": (c["i_s"], ref.get("steering_ratio")),
        "delta_off (°, steering offset)": (np.degrees(c["delta_off"]), None if d_ref is None else np.degrees(d_ref)),
    }, c["segment"])
    step = max(1, len(c["t"]) // 6000)  # plot speed only
    yaw = figures.overlay(c["t"][::step], {"r measured, offset removed": np.degrees(c["r_meas"][::step]),
                                           "r predicted": np.degrees(c["r_pred"][::step])}, "Yaw rate (°/s)",
                          "Prediction one step ahead with the current parameters")
    yaw.update_layout(height=380, xaxis_title="Drive time (s)")
    notice = "; ".join(result.prior.warnings)
    return TabOutput(
        figures=[params, yaw], rows=tables.nominal_online_rows(result, ref), notice=notice,
        nominal={"Cf0": s.final["Cf"], "Cr0": s.final["Cr"], "Iz": result.prior.Iz},
    )


def run_d(segments: list[Upload], iso: dict[str, Upload], t_max: float | None = 10.0,
          min_points: float | None = 4000, band_pct: float | None = 30, refs: Upload = None) -> TabOutput:
    """Run (d), online: batch prior from ISO logs, then buckets + TLS over the drive.

    Args:
        segments: Ego uploads in drive order (None entries are skipped), e.g. a long drive cut by ``split_segments``.
        iso: ISO key (``step``, ``sweep``, ``ramp``) → ego upload or None, for the prior.
        t_max: Largest torque command in Nm (normalises torque).
        min_points: Points needed before the first fit.
        band_pct: Band around the prior in %, 0 = no band.
        refs: Multi-file upload ``(contents list, name list)`` with each segment's ``<name>-gt.csv`` and
            ``<name>-sim-truth.csv`` (or one joined gt + sim-truth log with a ``Segment`` column), or None. Scoring only: gives reference ``K_lat``, ``u_fr``.

    Returns:
        Panel D content, or only ``error`` when the run is blocked.
    """
    try:
        t_max, min_points, band_pct = _number(t_max), _number(min_points), _number(band_pct)
        cfg = EpsOnlineConfig(t_max=10.0 if t_max is None else t_max,
                              min_points_total=4000 if min_points is None else int(min_points),
                              sanity_band=0.0 if band_pct is None else band_pct / 100)
        if cfg.t_max <= 0:
            raise ValueError("t_max must be above 0")
        if cfg.sanity_band < 0:
            raise ValueError("band must be 0 or more")
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            logs = _segment_tables(segments, folder)
            if not logs:
                raise ValueError("no drive segment: upload at least one ego log")
            iso_logs = [eps_inputs.from_table(t, n) for n, t in _segment_tables(list(iso.values()), folder)]
            prior_fit = eps_run.identify_prior(iso_logs, cfg) if iso_logs else None
            prior = prior_fit.prior if prior_fit else LatPrior()
            # Band 0 = the prior is shown for comparison only: no start value, no clamp.
            used = prior if cfg.sanity_band > 0 else LatPrior()
            result = eps_run.identify([eps_inputs.from_table(t, n) for n, t in logs], used, cfg)
            result.prior = prior
            reference = _eps_reference(segments, refs, cfg, folder)
    except ValueError as err:
        return TabOutput(error=str(err))

    c, pts = result.trace.columns, result.trace.points
    k_final, k_fit = float(c["K_lat"][-1]), float(c["K_lat_fit"][-1])
    clamped = np.isfinite(k_fit) and not np.isclose(k_final, k_fit)
    online = f"Online, held at band edge (fit {k_fit:.3g})" if clamped else "Online"
    lines_k = {online: k_final, "ISO prior": result.prior.K_lat0}
    if reference is not None:  # dashed lines show the clean-signal reference when there is one
        lines_k = {online: k_final, "Reference": reference[0]}
        dashed, label = {"K_lat": reference[0], "u_fr": reference[1]}, "Reference"
    else:  # else the ISO prior; a non-positive prior is meaningless (see notice) and would squash the line
        dashed, label = {"K_lat": result.prior.K_lat0, "u_fr": result.prior.u_fr0}, "ISO prior"
    cloud = figures.torque_cloud(pts["a_lat"], pts["u"], lines_k)
    n_points = sum(c[k] for k in c if k.startswith("n_b"))
    lines = figures.traces(c["t"], {  # third row: why the first two start late
        "K_lat (m/s² per u)": (c["K_lat"], dashed["K_lat"]),
        "u_fr": (c["u_fr"], dashed["u_fr"]),
        f"Points in buckets (fit needs {cfg.min_points_total}, each bucket ≥ {cfg.bucket_min_points})":
            (n_points, float(cfg.min_points_total), f"{cfg.min_points_total} points needed"),
    }, c["segment"], ref_label=label, first_fit=result.t_first_fit)
    notes = list(result.warnings)
    if result.t_first_fit is None:
        notes.append(f"never enough points to fit ({int(c['accepted'].sum())} accepted, "
                     f"{cfg.min_points_total} needed, every bucket ≥ {cfg.bucket_min_points}); values held at the prior")
    if prior_fit is not None and prior_fit.raw is not None and prior_fit.prior.K_lat0 is None:
        notes.append(f"ISO logs gave K_lat0 = {prior_fit.raw[0]:.3g} (≤ 0, torque falls as cornering grows): not a "
                     "car property, so no prior and no band are used (in the simulator, open-loop EPS torque has "
                     "no tyre aligning torque)")
    if clamped:
        notes.append(f"K_lat held at the ±{cfg.sanity_band * 100:g} % band edge: the fit says {k_fit:.3g}")
    if refs and reference is None:
        notes.append("references given, but no segment had both its gt and sim-truth file with a hands-off "
                     "point: no reference K_lat, u_fr")
    return TabOutput(figures=[cloud, lines], rows=tables.eps_online_rows(result, reference), notice="; ".join(notes))


def _eps_reference(segments: list[Upload], refs: Upload, cfg: EpsOnlineConfig, folder: Path):
    """Reference K_lat, u_fr from the segments' gt + sim truth (scoring only), or None.

    Each segment ``<name>-ego.csv`` is matched with ``<name>-gt.csv`` and ``<name>-sim-truth.csv``
    from the multi-file upload; a joined gt or sim-truth log is cut by its ``Segment`` column first.
    The clean signals go through ``evaluate.scoring.eps_reference``.
    """
    if not refs:
        return None
    files = {}
    for c, n in zip(*refs):
        kind = "sim-truth" if n.endswith("-sim-truth.csv") else "gt"
        files |= {Path(name).name: (data, name) for data, name in uploads.split_segments((c, n), kind)}
    triples = []
    for i, up in enumerate(segments):
        if up is None:
            continue
        name = Path(up[1]).stem.removesuffix("-ego")
        gt, truth = files.get(f"{name}-gt.csv"), files.get(f"{name}-sim-truth.csv")
        if gt is None or truth is None:
            continue
        log = uploads.load_pair(up, gt, folder / f"r{i}", truth)
        triples.append((log.ego, log.gt, log.refs))
    return eps_reference(triples, cfg) if triples else None


def _segment_tables(segment_uploads: list[Upload], folder: Path) -> list[tuple[str, dict]]:
    """M12 on each ego upload, in order → ``(name, cleaned ego table)``. Missing uploads are skipped."""
    out = []
    for i, up in enumerate(segment_uploads):
        log = uploads.load_pair(up, None, folder / f"s{i}")
        if log is not None:
            out.append((Path(up[1]).stem.removesuffix("-ego"), log.ego))
    return out


def _number(value) -> float | None:
    """A number box value → float, or None when empty."""
    if value is None or value == "":
        return None
    return float(value)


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
    a_segs = [layout.upload_id("a", seg, "ego") for seg in layout.SEGMENTS]
    a_long = layout.upload_id("a", "long", "file")
    a_keys = a_segs + [a_long] + [layout.upload_id("a", k, "file") for k in ("measured", "nominal", "reference")]
    d_long = layout.upload_id("d", "long", "file")
    d_keys = [d_long] + [layout.upload_id("d", k, "ego") for k, _ in layout.D_ISO_LOGS] + ["d-refs-file"]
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

    for tab, keys in (("a", a_keys), ("d", d_keys), ("o", o_keys)):
        _register_autoload(app, tab, keys)

    @app.callback(Output("a-slots", "style"), Output("a-long", "style"), Output("a-ktbar", "value"),
                  Input("a-drive", "value"))
    def show_drive_boxes(drive):
        return (shown, hidden, 0.0) if drive == "normal" else (hidden, shown, 115.0)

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
        if isinstance(filename, list):  # multi-file box
            return f"{len(filename)} files: " + ", ".join(filename) if filename else "Choose csv…"
        return filename or "Choose csv…"

    @app.callback(*[Output(tid,'disabled') for tid,_,_ in layout.O_THRESHOLDS],Input('o-backend','value'))
    def lock_simulation_thresholds(backend):
        return tuple(backend != 'legacy' and tid.startswith('o-gate-') for tid, _, _ in layout.O_THRESHOLDS)

    a_numbers = [State(i, "value") for i, _, _ in layout.A_NUMBERS]
    d_numbers = [State(i, "value") for i, _, _ in layout.D_NUMBERS]

    @app.callback(*_outputs("a", 2), Output("a-nominal", "data"), Input("a-run", "n_clicks"), *_states(a_keys),
                  State("a-drive", "value"), *a_numbers, prevent_initial_call=True)
    def on_run_a(_, *values):
        up = _collect(a_keys, values[: 2 * len(a_keys)])
        drive, Cf0, Cr0, k_tbar, repeat = values[2 * len(a_keys):]
        segments = [up[k] for k in a_segs] if drive == "normal" else uploads.split_segments(up[a_long])
        out = run_a(segments, up["a-measured-file"], up["a-nominal-file"], up["a-reference-file"],
                    Cf0, Cr0, k_tbar, repeat)
        return (*_show(out, 2), out.nominal)

    @app.callback(*_outputs("d", 2), Input("d-run", "n_clicks"), *_states(d_keys), *d_numbers, prevent_initial_call=True)
    def on_run_d(_, *values):
        up = _collect(d_keys, values[: 2 * len(d_keys)])
        t_max, min_points, band = values[2 * len(d_keys):]
        iso = {k: up[layout.upload_id("d", k, "ego")] for k, _ in layout.D_ISO_LOGS}
        segments = uploads.split_segments(up[d_long])
        return _show(run_d(segments, iso, t_max, min_points, band, refs=up["d-refs-file"]), 2)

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
        return f"Vehicle nominal: learned in online (a), Cf0 = {from_a['Cf0']:.4g}, Cr0 = {from_a['Cr0']:.4g}"
    return "Vehicle nominal: not run, upload a nominal set below"


def _outputs(tab: str, n_plots: int) -> list[Output]:
    """Plots, table, notice, error of one panel, in ``_show`` order."""
    plots = [Output(f"{tab}-plot-{i}", "figure") for i in range(n_plots)]
    return plots + [Output(f"{tab}-table", "children"), Output(f"{tab}-notice", "children"),
                    Output(f"{tab}-error", "children")]


def _register_autoload(app: Dash, tab: str, keys: list[str]) -> None:
    """ "Load test files" of tab (a), (d) or Sidebar O: fills each upload box with its fixed simulator file.

    Tabs (a) and (d) load the test drive picked in ``<tab>-drive``; boxes that drive does not use keep their files.
    """
    ids = [{"type": "upload", "index": k} for k in keys]
    states = [State(f"{tab}-drive", "value")] if tab in ("a", "d") else []

    @app.callback(*[Output(i, "contents") for i in ids], *[Output(i, "filename") for i in ids],
                  Output(f"{tab}-autoload-status", "children"),
                  Input(f"{tab}-autoload", "n_clicks"), *states, prevent_initial_call=True)
    def autoload(_, drive=None):
        found, missing = presets.load(tab, drive=drive)
        used = presets.files(tab, drive=drive)
        values = [found.get(k) if k in used else (no_update, no_update) for k in keys]
        n_files = sum(len(v[1]) if isinstance(v[1], list) else 1 for v in found.values())
        status = f"Loaded {n_files} files from data/sim."
        if missing:
            names = [p.name for p in missing]
            listed = ", ".join(names[:3]) + (f" and {len(names) - 3} more" if len(names) > 3 else "")
            status += f" Missing: {listed}. Press \"Run simulator\" first."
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
