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


def upload_id(tab: str, log: str, kind: str) -> str:
    """Id of one upload box, e.g. ``"a-circle-ego"``.

    Args:
        tab: ``"a"`` or ``"d"``.
        log: Manoeuvre key, or ``"measured"`` / ``"reference"``.
        kind: ``"ego"``, ``"gt"`` or ``"file"``.

    Returns:
        The component id.
    """
    return f"{tab}-{log}-{kind}"


def build_layout() -> html.Div:
    """The whole page: title, then one tab per feature.

    Returns:
        Root component.
    """
    return html.Div([
        dcc.Tabs(parent_style={"borderBottom": "1px solid var(--line)"}, children=[
            tab_a(),
            placeholder_tab("(b) State"),
            placeholder_tab("(c) Slow"),
            tab_d(),
            placeholder_tab("(e) Driver"),
        ]),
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
    return dcc.Tab(label="(a) Nominal", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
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
    return dcc.Tab(label="(d) EPS", style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.Div(className="app", children=[sidebar, panel]))


def placeholder_tab(label: str) -> dcc.Tab:
    """A tab that is not linked yet ((b), (c), (e)).

    Args:
        label: Tab label, e.g. ``"(b) State"``.

    Returns:
        The tab with a one-line "not linked yet" text.
    """
    return dcc.Tab(label=label, style=TAB_STYLE, selected_style=TAB_SELECTED_STYLE,
                   children=html.P(f"{label}: not linked yet.", className="placeholder"))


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


def _panel(tab: str, title: str, subtitle: str, n_plots: int) -> html.Section:
    """Panel: heading, error line, notice, plots ``<tab>-plot-<i>``, table ``<tab>-table``."""
    return html.Section(className="panel", children=[
        html.Div(className="panel-head", children=html.Div([html.H2(title), html.P(subtitle)])),
        html.P(id=f"{tab}-error", className="error"),
        html.P(id=f"{tab}-notice", className="notice"),
        dcc.Loading(html.Div(className="plots" if n_plots > 1 else "plots one", children=[
            dcc.Graph(id=f"{tab}-plot-{i}", figure=figures.empty(), className="plot-graph")
            for i in range(n_plots)
        ])),
        html.Div(id=f"{tab}-table", className="table-card"),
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
