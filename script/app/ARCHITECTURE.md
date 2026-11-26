# UI architecture, M11

A thin layer. All the work happens in M12, (a), (d) and Member B's `vde/` online pipeline; the app only moves data and draws it.

## Folder layout

```
script/app/
├── __main__.py   # python -m script.app → localhost:8050
├── layout.py     # the page: tabs, sidebars, panels (from ui/index.html)
├── callbacks.py  # Run → run_a / run_d / run_closed_loop / online.run_online, tab switch
├── online.py     # Run online: frames → vde OnlinePipeline → panels (b), (c), (e)
├── uploads.py    # upload → temp file → log_loader.load
├── figures.py    # plotly figures (pure)
├── tables.py     # table rows: estimate, reference, error %, status (pure)
└── assets/
    └── styles.css  # ui/styles.css without the :checked state rules
```

## Data flow (tab (a); (d) is the same with EPS)

```mermaid
flowchart LR
    UP["dcc.Upload<br/>ego, gt, measured, reference"] --> UPL["uploads.py<br/>temp file → log_loader.load"]
    UPL -->|Log| CB["callbacks.run_a"]
    CB -->|Log.ego| FT["nominal.inputs.from_table"]
    FT -->|EgoLog| ID["nominal.run.identify"]
    ID -->|NominalResult| CB
    CB --> FIG["figures.py"]
    CB --> TAB["tables.py"]
    UPL -->|Log.gt| FIG
    FIG --> PAGE["panel A"]
    TAB --> PAGE
```

1. User uploads files and presses Run.
2. `uploads.py` writes each upload to a temp folder and runs M12 on each ego/gt pair.
3. `from_table` turns `Log.ego` into the estimator's own log type.
4. `identify` runs (a) or (d) in memory. Nothing is written to `data/`.
5. `figures.py` and `tables.py` turn the result (and `Log.gt`) into plots and rows.
6. Any `ValueError` (missing column, missing measured row, no log) becomes a red error line. Nothing else is shown.

## Online flow (tabs (b), (c), (e))

Sidebar O lives once, outside the tabs; selecting (b), (c) or (e) shows it with that tab's panel.

1. `member_a_adapter.read_nominal` combines the measured file with the nominal set (override upload, else the `a-nominal` store from the last Run (a)).
2. `member_a_adapter.read_ego` turns the raw ego csv into frames with original sample times.
3. `OnlinePipeline.step` runs once per frame with Member B's experimental config, gate and hands-on thresholds from the sidebar.
4. M12 loads the same ego/gt/truth only for references. Output packets become arrays → `figures.estimate_vs_ref` / `flag_strip` / `overlay` and `tables.metric_row` / `row`.

## Closed-loop view (tab (e))

Below the online panel (e): upload `<scenario>-closed-loop.csv` from the simulator, press Show closed loop. `run_closed_loop` plots `T_driver_model` with `T_EPS`, and `lateral_offset` (AC-10). Independent of Run online.

## Rules

- **No logic in the app.** Estimation lives in the estimators, cleaning in M12.
- **Estimators get `Log.ego` only.** `Log.gt` goes to the plots, never to `identify` (FR-U8).
- **Pure where possible.** `figures.py`, `tables.py`, `run_a`, `run_d` have no Dash state, so tests call them directly.

## Requirements covered

| ID | Where |
|---|---|
| FR-U1, FR-U2 | `layout.py`, `uploads.py` |
| FR-U8 | `uploads.load_pair`, `callbacks.run_a` / `run_d` |
| FR-U9 | `figures.output_error` |
| FR-U12 | `callbacks.run_d` notice |
| FR-U4 | `callbacks.start_line`, `a-nominal` store |
| FR-U5 | Sidebar O thresholds → `online._config` |
| FR-U10 | `figures.overlay` note on `T_driver_ecu` |
| FR-U11 | `online._state_notice` |
