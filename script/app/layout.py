"""What the page looks like: tabs, sidebars, panels. Ported from ``ui/index.html``.

No logic here. Upload ids are ``{"type": "upload", "index": upload_id(...)}`` so one
callback can show every chosen file name.
"""

from dash import dcc, html

from . import figures

# Manoeuvre logs per tab: (key, title shown in the sidebar).
A_LOGS: tuple[tuple[str, str], ...] = (
    ("circle", "Circle (ISO 4138)"),
    ("step", "Step-steer (ISO 7401)"),
    ("sweep", "Sine sweep (ISO 7401)"),
)
D_LOGS: tuple[tuple[str, str], ...] = (
    ("step", "Step"),
    ("sweep", "Sine sweep"),
    ("ramp", "Slow ramp"),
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
)
# Sidebar O thresholds: (id, label, default). Defaults: FR-C1 gate, Member B's experimental hands-on.
O_THRESHOLDS: tuple[tuple[str, str, float], ...] = (
    ("o-gate-ay", "Gate a_y_corr (m/s²)", 1.0),
    ("o-gate-v", "Gate v (m/s)", 8.0),
    ("o-hands-on", "Hands-on (Nm)", 0.5),
    ("o-hysteresis", "Hysteresis (Nm)", 0.25),
)
ONLINE_TABS: tuple[str, ...] = ("b", "c", "e")


def upload_id(tab: str, log: str, kind: str) -> str:
    """Id of one upload box, e.g. ``"a-circle-ego"``.

    Args:
        tab: ``"a"``, ``"d"`` or ``"o"`` (Sidebar O).
        log: Manoeuvre key, or ``"measured"`` / ``"reference"`` / ``"nominal"`` / an ``O_FILES`` key.
        kind: ``"ego"``, ``"gt"`` or ``"file"``.

    Returns:
        The component id.
    """
    return f"{tab}-{log}-{kind}"


def build_layout() -> html.Div:
    """The whole page: one tab per feature, then the online view shared by (b), (c), (e).

    Tabs (a) and (d) hold their own sidebar and panel. Tabs (b), (c), (e) are empty: the
    ``online`` view below the tab bar is shown for them instead, so Sidebar O exists once
    (FR-U1). ``a-nominal`` keeps the last Run (a) nominal set for Sidebar O (FR-U4).

    Returns:
        Root component.
    """
    return html.Div([
        dcc.Store(id="a-nominal"),
        dcc.Tabs(id="tabs", value="a", parent_style={"borderBottom": "1px solid var(--line)"}, children=[
            tab_a(),
            _online_tab("b", "(b) State"),
            _online_tab("c", "(c) Slow"),
            tab_d(),
            _online_tab("e", "(e) Driver"),
        ]),
        online_view(),
    ])


def tab_a() -> dcc.Tab:
    """Tab (a): sidebar A (3 log pairs, measured, reference, Run) and panel A.

    Panel A: error line, circle plot, output-error plot, parameter table.

    Returns:
        The tab.
    """
    sidebar = _sidebar("a", "Run identification (a)", [
        _group("Manoeuvre logs", "ego columns: t, Steering wheel angle, Lateral acceleration raw, "
               "Yaw rate raw, Vehicle speed. gt only feeds the output error.",
               [_pair("a", key, title) for key, title in A_LOGS]),
        _group("Measured parameters (required)", "parameter, value, source. Rows: m, lf, lr, steering_ratio; "
               "optional Iz.", [_upload(upload_id("a", "measured", "file"), "csv")]),
        _group("Reference parameters (optional)", "Simulator only. e.g. Cf0, Cr0, K_us, Iz.",
               [_upload(upload_id("a", "reference", "file"), "csv")]),
    ])
    panel = _panel("a", "Nominal identification", "Offline, once, from ISO 4138 and ISO 7401 logs.", 2)
    return dcc.Tab(label="(a) Nominal", value="a", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.Div(className="app", children=[sidebar, panel]))


def tab_d() -> dcc.Tab:
    """Tab (d): sidebar D (3 log pairs, reference, Run) and panel D.

    Panel D: error line, no-``T_req`` notice, output-error plot, parameter table.

    Returns:
        The tab.
    """
    sidebar = _sidebar("d", "Run identification (d)", [
        _group("EPS logs", "ego columns: t, Steering wheel angle, Steering wheel speed, Steering torque, "
               "Steering motor torque, Vehicle speed. Optional: T_req. gt gives Steering robot angle.",
               [_pair("d", key, title) for key, title in D_LOGS]),
        _group("Reference parameters (optional)", "Simulator or bench. Names: J_c, B_c, k_tb, T_fric, tau_d, "
               "f_bw, delta_rate (SI).", [_upload(upload_id("d", "reference", "file"), "csv")]),
    ])
    panel = _panel("d", "EPS model and identification", "Offline, from step, sine sweep and slow ramp logs.", 1)
    return dcc.Tab(label="(d) EPS", value="d", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.Div(className="app", children=[sidebar, panel]))


def _online_tab(tab: str, label: str) -> dcc.Tab:
    """An empty tab header for (b), (c) or (e). Its content is ``online_view``."""
    return dcc.Tab(label=label, value=tab, style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE)


def online_view() -> html.Div:
    """Sidebar O and panels B, C, E. Hidden until tab (b), (c) or (e) is selected.

    One Run online fills all three panels; ``callbacks`` shows the panel of the selected tab.

    Returns:
        The view.
    """
    mode=_group('Estimator mode','Integrated B uses one joint state/bank/AY-bias observer with reviewed M10 wheel/noise and nominal Cf/Cr/Iz assumptions. Previous modes remain available. M6 stays locked.',[
        dcc.Dropdown(id='o-backend',options=[
            {'label':'Simulation estimates — M6 locked','value':'simulation'},
            {'label':'Legacy baseline','value':'legacy'},
            {'label':'Online bias comparison — M6 locked','value':'bias_comparison'},
            {'label':'Integrated online B — M6 locked','value':'integrated'}],value='integrated',clearable=False,
            style={'backgroundColor':'var(--panel)','borderColor':'var(--line)'}),
        html.Label('Simulation IMU replay rate'),
        dcc.Dropdown(id='o-imu-rate',options=[{'label':'100 Hz exported sources','value':100},
            {'label':'50 Hz source-hold replay','value':50}],value=100,clearable=False,
            style={'backgroundColor':'var(--panel)','borderColor':'var(--line)'}),
        html.Small('50 Hz holds original even gyro/AY sources; integrated B and bias comparison also hold AX. Road slope remains at 50 Hz; no interpolation.',className='hint'),
    ])
    files = [_group(title, hint, [_upload(upload_id("o", key, "file"), "csv")]) for key, title, hint in O_FILES]
    start = _group("Start values", "Nominal set: from the last Run (a), or the override file below (wins).", [
        html.P("Vehicle nominal: not run, upload a nominal set below", id="o-start", className="start-line"),
        _upload(upload_id("o", "nominal", "file"), "Nominal set (override): Cf0, Cr0, Iz"),
    ])
    thresholds = _group("Thresholds", "Gate values change when (c) may update parameters. Hands-on values "
                        "change the flag in (e) (FR-U5).", [html.Div(className="two", children=[
                            html.Label(className="field", children=[
                                html.Span(label), dcc.Input(id=tid, type="number", value=value, step=0.05,disabled=True)])
                            for tid, label, value in O_THRESHOLDS])])
    sidebar = _sidebar("o", "Run online estimation", [mode]+files + [start, thresholds])
    panels = html.Div(className="online-panels", children=[
        _panel("b", "State estimation", "Simulation: states, bank, grade, biases and corrected AY with quality. Legacy remains selectable.", 4),
        _panel("c", "Slow parameter adaptation", "Online: excitation gate (M5), RLS Cf/m, Cr/m (M6).", 4),
        _panel("e", "Driver", "Online: T_driver = T_sens − T_EPS − T_aligning, hands-on (M9).", 3,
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


def table(rows: list[dict]) -> html.Table | None:
    """Parameter table from ``tables`` rows. Status cells get a ``pass`` / ``fail`` class.

    Args:
        rows: One dict per row, same keys in every row.

    Returns:
        The table, or None when there are no rows.
    """
    if not rows:
        return None
    columns = list(rows[0])
    body = [html.Tr([html.Td(r[c], className=r[c].lower() if c == "Status" else None) for c in columns])
            for r in rows]
    return html.Table([html.Thead(html.Tr([html.Th(c) for c in columns])), html.Tbody(body)])


def _sidebar(tab: str, run_label: str, groups: list) -> html.Aside:
    """Sidebar: scrolling upload groups, then the Run button."""
    return html.Aside(className="sidebar", children=[
        html.Div(className="sidebar-scroll", children=groups),
        html.Div(className="run-box", children=html.Div(className="run-actions", children=[
            html.Button(run_label, id=f"{tab}-run", className="btn btn-run"),
        ])),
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
        dcc.Loading(html.Div(className="plots" if n_plots > 1 else "plots one", children=[
            dcc.Graph(id=f"{tab}-plot-{i}", figure=figures.empty(), className="plot-graph",
                      style={'height':'auto','minHeight':'360px'} if tab=='b' else {})
            for i in range(n_plots)
        ])),
        html.Div(id=f"{tab}-table", className="table-card"),
        *(extra or []),
    ])


def _pair(tab: str, log: str, title: str) -> html.Div:
    """One manoeuvre: an ego upload and an optional gt upload.

    Args:
        tab: ``"a"`` or ``"d"``.
        log: Manoeuvre key.
        title: Shown above the two boxes.

    Returns:
        The pair.
    """
    return html.Div(className="pair", children=[
        html.Span(title, className="pair-title"),
        _upload(upload_id(tab, log, "ego"), "ego log"),
        _upload(upload_id(tab, log, "gt"), "gt log (optional)"),
    ])


def _upload(component_id: str, label: str) -> html.Div:
    """One csv upload box with a label. Shows the file name once chosen.

    Args:
        component_id: Id from ``upload_id``.
        label: Text next to the box.

    Returns:
        The box.
    """
    return html.Div(className="field", children=[
        html.Span(label),
        dcc.Upload(
            id={"type": "upload", "index": component_id},
            accept=".csv",
            className="upload",
            children=html.Div("Choose csv…", id={"type": "upload-name", "index": component_id}),
        ),
    ])
