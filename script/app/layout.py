"""What the page looks like: tabs, sidebars, panels. Ported from ``ui/index.html``.

No logic here. Upload ids are ``{"type": "upload", "index": upload_id(...)}`` so one
callback can show every chosen file name.
"""

from dash import dcc, html

from script.estimators.online.evaluate.experiments import DRIVE

from . import figures
from .online import DEFAULT_ONLINE_BACKEND

# Drive segments for the online tabs (a) and (d): one ego log each, run in this order.
SEGMENTS: tuple[str, ...] = ("seg1", "seg2", "seg3", "seg4", "seg5", "seg6")
# What each simulator scenario teaches, shown next to its file name in the segment slots.
SCENARIO_ROLES: dict[str, str] = {
    "straight": "standstill, then straight to 27 m/s → gyro offset, steering offset",
    "lane_keep": "lane keeping at 22 m/s, driver hands on → i_s, k",
    "circle": "circle, speed 5 → 22 m/s → k at many speeds",
    "driver_override": "driver takes over at 18 m/s → k, i_s; tests the driver gate",
    "step_steer": "ISO 7401 step at 22 m/s",
    "sine_sweep": "ISO 7401 sine sweep at 22 m/s",
    "slow_ramp": "slow ramp at 2.8 m/s (dropped by the 15 m/s gate)",
}


def segment_label(i: int, scenario: str) -> str:
    """Label of one upload slot: which file to load and what it is for.

    Args:
        i: Slot number, from 1.
        scenario: Simulator scenario name, e.g. ``"straight"``.

    Returns:
        e.g. ``"1. straight-ego.csv — standstill, then straight …"``.
    """
    return f"{i}. {scenario}-ego.csv — {SCENARIO_ROLES.get(scenario, '')}"


SEGMENT_LABELS: tuple[str, ...] = tuple(segment_label(i, name) for i, name in enumerate(DRIVE, 1))
# ISO logs that give tab (d) its batch prior K_lat0, u_fr0: (key, title).
D_ISO_LOGS: tuple[tuple[str, str], ...] = (
    ("step", f"step_steer-ego.csv — {SCENARIO_ROLES['step_steer']}"),
    ("sweep", f"sine_sweep-ego.csv — {SCENARIO_ROLES['sine_sweep']}"),
    ("ramp", f"slow_ramp-ego.csv — {SCENARIO_ROLES['slow_ramp']}"),
)
# Number inputs per online tab: (id, label, default). Empty = not used.
A_NUMBERS: tuple[tuple[str, str, float | None], ...] = (
    ("a-cf0", "Cf0 by hand (N/rad), overrides the file", None),
    ("a-cr0", "Cr0 by hand (N/rad), overrides the file", None),
    ("a-ktbar", "Torsion-bar stiffness k_tbar (Nm/rad), 0 = no twist correction", 0.0),
)
D_NUMBERS: tuple[tuple[str, str, float | None], ...] = (
    ("d-tmax", "t_max: largest torque command (Nm)", 10.0),
    ("d-minpts", "Points needed before the first fit", 4000),
    ("d-band", "Band around the ISO prior (±%), 0 = no band", 30),
)

# dcc.Tabs ships its own light styles; these match the mock's dark tab bar.
TAB_STYLE = {"background": "var(--bg)", "color": "var(--muted)", "border": "none",
             "borderBottom": "2px solid transparent", "padding": "10px 14px"}
TAB_SELECTED_STYLE = TAB_STYLE | {"color": "var(--text)", "borderBottom": "2px solid var(--teal)"}


# Sidebar O uploads: (key, title, hint). One ego log for (b), (c), (e) together.
O_FILES: tuple[tuple[str, str, str], ...] = (
    ("ego", "ego log (required)", "Raw simulator ego export (t + 42 columns, 10 ms). Member B's pipeline "
     "reads it directly to keep the original sample times."),
    ("gt", "gt log (optional)", "Same test. References (beta_ref, vy_ref, r_ref, b_r_ref) are derived from it. "
     "Without it, every row shows No reference."),
    ("truth", "Simulator truth signals (optional)", "Simulator only. t + beta_ref, vy_ref, b_r_ref, … "
     "Replaces the gt-derived column and counts as Reference."),
    ("reference", "Reference parameters (optional)", "Simulator only. Cf (or Cf0), Cr (or Cr0), m, K_us. "
     "Tab (c) scores Cf/m, Cr/m against them."),
    ("measured", "Measured parameters (required)", "parameter, value, source. Rows: m, lf, lr, steering_ratio; "
     "optional Iz. Same file as tab (a)."),
    ("handwheel", "Closed-loop steering calibration (M9)", "Upload vehicle-handwheel.csv from the same "
     "simulator run as the ego log. Required for Driver torque and hands-on."),
    ("tilt", "Road tilt observations (độ nghiêng mặt đường)", "Cho thẻ (c). Dùng tệp "
     "road-tilt-observations.csv cùng lượt với ego, ở 100 Hz."),
)
# Sidebar O thresholds: (id, label, default). Defaults: FR-C1 gate, Member B's experimental hands-on.
O_THRESHOLDS: tuple[tuple[str, str, float], ...] = (
    ("o-gate-ay", "Gate a_y_corr (m/s²)", 1.0),
    ("o-gate-v", "Gate v (m/s)", 8.0),
    ("o-hands-on", "Hands-on (Nm)", 0.5),
    ("o-hysteresis", "Hysteresis (Nm)", 0.25),
)
ONLINE_TABS: tuple[str, ...] = ("b", "c", "e")
# Panels whose figures set their own height (multi-row traces); the others use the fixed 360 px box.
AUTO_HEIGHT_TABS: tuple[str, ...] = ("a", "b", "d")
# Panels whose plots stack full width instead of side by side.
STACKED_TABS: tuple[str, ...] = ("a", "d")
# Tabs that always run the same simulator tests; they get a "Load test files" button.
FIXED_TEST_TABS: tuple[str, ...] = ("a", "d")
ONLINE_BACKENDS = {
    "integrated": "B tích hợp (mặc định)",
    "continuous": "B liên tục",
    "simulation": "Ước lượng mô phỏng",
    "bias_comparison": "So sánh độ lệch cảm biến",
    "legacy": "Bộ ước lượng cũ",
}


def upload_id(tab: str, log: str, kind: str) -> str:
    """Id of one upload box, e.g. ``"a-circle-ego"``.

    Args:
        tab: ``"a"``, ``"d"`` or ``"o"`` (Sidebar O).
        log: Segment / ISO-log key, or ``"measured"`` / ``"reference"`` / ``"nominal"`` / an ``O_FILES`` key.
        kind: ``"ego"``, ``"gt"`` or ``"file"``.

    Returns:
        The component id.
    """
    return f"{tab}-{log}-{kind}"


def build_layout(state_replay_url: str | None = None, *, driver_demo=None, demo_tab="e") -> html.Div:
    """The whole page: one tab per feature, then the online view shared by (b), (c), (e).

    Tabs (a) and (d) hold their own sidebar and panel. Tabs (b), (c), (e) are empty: the
    ``online`` view below the tab bar is shown for them instead, so Sidebar O exists once
    (FR-U1). ``a-nominal`` keeps the last Run (a) nominal set for Sidebar O (FR-U4).

    Returns:
        Root component.
    """
    return html.Div([
        dcc.Store(id="a-nominal"),
        sim_bar(),
        dcc.Tabs(id="tabs", value=demo_tab if driver_demo else "a", parent_style={"borderBottom": "1px solid var(--line)"}, children=[
            tab_a(),
            _online_tab("b", "(b) State"),
            _online_tab("c", "(c) Slow"),
            tab_d(),
            _online_tab("e", "(e) Driver"),
        ]),
        online_view(state_replay_url, driver_demo),
    ])


def sim_bar() -> html.Div:
    """Bar above the tabs: "Run simulator" makes every scenario's logs in ``data/sim``.

    Returns:
        The bar.
    """
    return html.Div(className="sim-bar", children=[
        html.Button("Run simulator", id="sim-run", className="btn btn-run"),
        html.Small("Runs every scenario in script/sim/configs and writes the logs to data/sim.", className="hint"),
        dcc.Loading(html.Div(id="sim-status", className="sim-status")),
    ])


def tab_a() -> dcc.Tab:
    """Tab (a), online: drive segments, measured file, stiffness prior, tuning, reference; panel A.

    Panel A: error line, notice, parameter traces, yaw-rate check, parameter table.

    Returns:
        The tab.
    """
    sidebar = _sidebar("a", "Run online (a)", [
        _group("Drive segments (in order)", "Files from data/sim/<scenario>/. Suggested drive below; any "
               "subset or other ego logs work. Each segment restarts the motion state; learned values carry over. "
               "Keep straight first: its standstill gives the gyro offset.",
               [_upload(upload_id("a", seg, "ego"), label) for seg, label in zip(SEGMENTS, SEGMENT_LABELS)]),
        _group("Measured parameters (required)", "parameter, value, source. Rows: m, lf, lr, steering_ratio "
               "(start value of i_s); optional Iz.",
               [_upload(upload_id("a", "measured", "file"), "vehicle-measured.csv (data/sim/<any scenario>/)")]),
        _group("Stiffness prior", "parameter, value: Cf0, Cr0, optional Iz. Online grip = k × prior; the "
               "front/rear ratio stays the prior's. Numbers typed below win over the file.",
               [_upload(upload_id("a", "nominal", "file"),
                        "vehicle-nominal.csv (data/sim/), or nominal-set.csv from offline (a)"),
                *[_number(i, label, v) for i, label, v in A_NUMBERS]]),
        _group("Reference parameters (optional)", "Simulator only. Cf0 (for k), steering_ratio, delta_off: scores k, i_s, delta_off.",
               [_upload(upload_id("a", "reference", "file"), "vehicle-reference.csv (data/sim/<any scenario>/)")]),
    ])
    panel = _panel("a", "Nominal parameters, learned online",
                   "k, i_s, delta_off from normal driving, one 10 ms sample at a time (paramsd-style EKF).", 2)
    return dcc.Tab(label="(a) Nominal", value="a", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.Div(className="app", children=[sidebar, panel]))


def tab_d() -> dcc.Tab:
    """Tab (d), online: ISO logs for the prior, drive segments, tuning; panel D.

    Panel D: error line, notice, torque/lateral-acceleration cloud, K_lat and u_fr traces, table.

    Returns:
        The tab.
    """
    sidebar = _sidebar("d", "Run online (d)", [
        _group("Drive segments (in order)", "Files from data/sim/<scenario>/. Suggested drive below; any "
               "subset or other ego logs work. Only closed-loop driving (lane_keep, driver_override) gives a "
               "consistent K_lat in the simulator.",
               [_upload(upload_id("d", seg, "ego"), label) for seg, label in zip(SEGMENTS, SEGMENT_LABELS)]),
        _group("ISO logs for the prior (optional)", "Files from data/sim/<scenario>/. Batch K_lat0, u_fr0 with "
               "the same gates and fit. Without them: no start value and no band.",
               [_upload(upload_id("d", key, "ego"), title) for key, title in D_ISO_LOGS]),
        _group("Tuning", "All other tuning values: script/estimators/online/TUNING.md.",
               [_number(i, label, v) for i, label, v in D_NUMBERS]),
        _group("References (optional, simulator)", "Select all <scenario>-gt.csv and <scenario>-sim-truth.csv "
               "files of the segments at once. Reference K_lat, u_fr = the same gates and fit on the clean "
               "simulator signals (true torque, true yaw rate, true hands-on flag). Scoring only.",
               [_upload(upload_id("d", "refs", "file"), "gt + sim-truth files of the segments (several)",
                        multiple=True)]),
    ])
    panel = _panel("d", "Steering torque per cornering, learned online",
                   "K_lat and friction u_fr from normal driving (torqued-style buckets + TLS line).", 2)
    return dcc.Tab(label="(d) EPS", value="d", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.Div(className="app", children=[sidebar, panel]))


def _online_tab(tab: str, label: str) -> dcc.Tab:
    """An empty tab header for (b), (c) or (e). Its content is ``online_view``."""
    return dcc.Tab(label=label, value=tab, style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE)


def online_view(state_replay_url: str | None = None, driver_demo=None) -> html.Div:
    """Sidebar O and panels B, C, E. Hidden until tab (b), (c) or (e) is selected.

    One Run online fills all three panels; ``callbacks`` shows the panel of the selected tab.

    Returns:
        The view.
    """
    mode = _group("Bộ ước lượng đang dùng", "Bạn có thể tải tệp và chạy với cấu hình mặc định.", [
        html.P(id="o-mode-summary", className="start-line",
               children=f"{ONLINE_BACKENDS[DEFAULT_ONLINE_BACKEND]} · 100 Hz"),
    ])
    preset = driver_demo or {}
    files = [_group(title, hint, [_upload(upload_id("o", key, "file"), "csv", preset.get(key))])
             for key, title, hint in O_FILES]
    start = _group("Start values", "Nominal set: from the last Run (a), or the override file below (wins).", [
        html.P("Vehicle nominal: not run, upload a nominal set below", id="o-start", className="start-line"),
        _upload(upload_id("o", "nominal", "file"), "Nominal set (override): Cf0, Cr0, Iz", preset.get("nominal")),
    ])
    thresholds = _group("Ngưỡng tùy chỉnh", "M9 dùng mô hình M10 ở ngưỡng mặc định. Đổi ngưỡng hands-on hoặc hysteresis để dùng bộ phân loại theo mô-men.", [
        html.Div(className="two", children=[
            html.Label(className="field", children=[
                html.Span(label), dcc.Input(id=tid, type="number", value=value, step=0.05,
                                           disabled=tid.startswith("o-gate-"))])
            for tid, label, value in O_THRESHOLDS
        ]),
    ])
    advanced = html.Details(id="o-advanced", className="group online-advanced", children=[
        html.Summary("Tùy chọn nâng cao"),
        html.Div(className="field", children=[
            html.Span("Bộ ước lượng"),
            dcc.Dropdown(id="o-backend", options=[
                {"label": label, "value": key} for key, label in ONLINE_BACKENDS.items()
            ], value=DEFAULT_ONLINE_BACKEND, clearable=False),
        ]),
        html.Div(className="field", children=[
            html.Span("Tần số nguồn cảm biến quán tính"),
            dcc.Dropdown(id="o-imu-rate", options=[
                {"label": "100 Hz · dùng mẫu gốc", "value": 100},
                {"label": "50 Hz · giữ mẫu nguồn", "value": 50},
            ], value=100, clearable=False),
            html.Small("Chế độ 50 Hz giữ dấu thời gian nguồn và không nội suy.", className="hint"),
        ]),
        thresholds,
    ])
    sidebar = _sidebar("o", "Chạy ước lượng từ tệp", [mode, *files, start, advanced])
    state = _panel("b", "State estimation",
                   "Simulation: states, bank, grade, biases and corrected AY with quality. Legacy remains selectable.", 4)
    if state_replay_url:
        state.children.insert(1, html.Div(className="group", children=[
            html.Button("Mở bản phát lại", id="b-state-replay", n_clicks=0, className="btn",
                        **{"aria-expanded":"false", "aria-controls":"b-state-replay-frame"}),
            html.P("Phát lại ba ca mô phỏng đã kiểm chứng cùng giá trị đối chiếu và độ phủ.", className="hint"),
            html.Div(id="b-state-replay-frame"),
        ]))
    slow = _panel("c", "Slow parameter adaptation (ước lượng tham số chậm)",
                  "Cf/m, Cr/m và K_us từ các tệp mô phỏng tải lên. M5 quyết định khi nào cập nhật.", 4)
    panels = html.Div(className="online-panels", children=[
        state,
        slow,
        _panel("e", "Driver", "Mô-men ước lượng được đối chiếu với T_driver_ref. Đồ thị thứ hai hiển thị tín hiệu lái và trợ lực EPS. "
               "Ở đồ thị Hands-on, nét vàng là dự đoán, nét đứt là lịch đặt tay, đường chấm là mức lực giữ mô phỏng. "
               "Dấu × đỏ là mẫu báo ON sau khi lịch đã chuyển sang OFF. Đồ thị Override so cờ can thiệp với lịch đổi mục tiêu lái.", 4,
               extra=[closed_loop_block()]),
    ])
    return html.Div(id="online", className="app", style={"display": "none"}, children=[sidebar, panels])


def closed_loop_block() -> html.Section:
    """Tab (e), closed loop: upload the simulator closed-loop file, show torques and lane offset (AC-10).

    Returns:
        The block.
    """
    return html.Section(className="closed-loop", children=[
        html.H3("Closed loop (simulator)"),
        html.P("Driver model M8 + EPS + vehicle on one column. File: <scenario>-closed-loop.csv "
               "(t, T_driver_model, T_EPS, lateral_offset)."),
        _upload(upload_id("e", "closed", "file"), "Closed-loop result"),
        html.Button("Show closed loop", id="e-closed-run", className="btn btn-run"),
        html.P(id="e-closed-error", className="error"),
        html.Div(className="plots", children=[
            dcc.Graph(id=f"e-closed-plot-{i}", figure=figures.empty("Upload a closed-loop file"),
                      className="plot-graph") for i in range(2)
        ]),
    ])


def table(rows: list[dict], columns: tuple[str, ...] | None = None) -> html.Table | None:
    """Parameter table from ``tables`` rows. Status cells get a ``pass`` / ``fail`` class.

    Args:
        rows: One dict per row, same keys in every row.
        columns: Columns to show, in order; those missing from the rows are skipped. None = all.

    Returns:
        The table, or None when there are no rows.
    """
    if not rows:
        return None
    columns = [c for c in columns if c in rows[0]] if columns else list(rows[0])
    body = [html.Tr([html.Td(r[c], className=r[c].lower() if c == "Status" else None) for c in columns])
            for r in rows]
    return html.Table([html.Thead(html.Tr([html.Th(c) for c in columns])), html.Tbody(body)])


def _sidebar(tab: str, run_label: str, groups: list) -> html.Aside:
    """Sidebar: scrolling upload groups, then the Run button ("Load test files" too in (a), (d))."""
    return html.Aside(className="sidebar", children=[
        html.Div(className="sidebar-scroll", children=groups),
        html.Div(className="run-box", children=[
            html.Div(className="run-actions", children=[
                *([html.Button("Load test files", id=f"{tab}-autoload", className="btn",
                               title="Fill every box with this tab's fixed simulator files from data/sim")]
                  if tab in FIXED_TEST_TABS else []),
                html.Button(run_label, id=f"{tab}-run", className="btn btn-run"),
            ]),
            *([html.P(id=f"{tab}-autoload-status", className="run-status")] if tab in FIXED_TEST_TABS else []),
        ]),
    ])


def _group(title: str, hint: str, children: list) -> html.Section:
    """One sidebar section: title, hint, content."""
    return html.Section(className="group", children=[
        html.Span(title, className="group-title"), html.Small(hint, className="hint"), *children,
    ])


def _panel(tab: str, title: str, subtitle: str, n_plots: int, extra: list | None = None) -> html.Section:
    """Panel: heading, error line, notice, plots ``<tab>-plot-<i>``, table ``<tab>-table``, then ``extra``."""
    return html.Section(id=f"panel-{tab}", className="panel", children=[
        html.Div(className="panel-head", children=html.Div([html.H2(title), html.P(subtitle)])),
        html.P(id=f"{tab}-error", className="error"),
        html.P(id=f"{tab}-notice", className="notice"),
        dcc.Loading(html.Div(className="plots" if n_plots > 1 and tab not in STACKED_TABS else "plots one", children=[
            dcc.Graph(id=f"{tab}-plot-{i}", figure=figures.empty(), className="plot-graph",
                      style={'height':'auto','minHeight':'360px'} if tab in AUTO_HEIGHT_TABS else {})
            for i in range(n_plots)
        ])),
        html.Div(id=f"{tab}-table", className="table-card"),
        *(extra or []),
    ])


def _number(component_id: str, label: str, value: float | None) -> html.Div:
    """One number box with a label (online tuning in tabs (a), (d))."""
    return html.Div(className="field", children=[
        html.Span(label),
        dcc.Input(id=component_id, type="number", value=value, debounce=True, className="number"),
    ])


def _upload(component_id: str, label: str, preset=None, multiple: bool = False) -> html.Div:
    """One csv upload box with a label. Shows the file name(s) once chosen.

    Args:
        component_id: Id from ``upload_id``.
        label: Text next to the box.
        multiple: Accept several files at once (contents and filename become lists).

    Returns:
        The box.
    """
    return html.Div(className="field", children=[
        html.Span(label),
        dcc.Upload(
            id={"type": "upload", "index": component_id},
            accept=".csv",
            className="upload",
            multiple=multiple,
            contents=preset[0] if preset else None, filename=preset[1] if preset else None,
            children=html.Div(preset[1] if preset else "Choose csv…", id={"type": "upload-name", "index": component_id}),
        ),
    ])
