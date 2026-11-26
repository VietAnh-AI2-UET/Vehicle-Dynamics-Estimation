# UI functions, M11

Every class and function in `script/app/`. `_name` = private to its file. Tests: `tests/test_app.py`.

## Call order

```
__main__.main
└── create_app
    ├── layout.build_layout
    │   ├── tab_a, tab_d          → _pair ×3, _upload
    │   └── placeholder_tab ×3
    └── callbacks.register
        ├── on file chosen → show_file_name
        ├── on Run (a) → run_a → _show → layout.table
        │   ├── uploads.load_pair ×3        → Log
        │   ├── nominal.inputs.from_table   → EgoLog
        │   ├── nominal.run.identify
        │   ├── figures.circle_fit, figures.output_error
        │   └── tables.nominal_rows
        └── on Run (d) → run_d → _show → layout.table
            ├── uploads.load_pair ×3
            ├── EPS.inputs.from_table       → EpsLog
            ├── EPS.run.identify
            ├── figures.output_error
            └── tables.eps_rows
        on Show closed loop (e) → run_closed_loop
            ├── uploads.read_closed_loop
            └── figures.overlay ×2
```

## Types

| Type | File | Holds |
|---|---|---|
| `Upload` | `uploads.py` | `(base64 data URL, file name)` from `dcc.Upload`, or None |
| `TabOutput` | `callbacks.py` | `figures`, `rows`, `notice`, `error` of one Run |

## Constants

| Constant | File | Meaning |
|---|---|---|
| `ASSETS` | `__main__.py` | `script/app/assets/` |
| `A_LOGS`, `D_LOGS` | `layout.py` | Manoeuvre keys and titles per tab |
| `TAB_STYLE`, `TAB_SELECTED_STYLE` | `layout.py` | Dark tab bar (dcc.Tabs ships light styles) |
| `NOMINAL_TARGETS`, `EPS_TARGETS` | `tables.py` | Target error % per parameter (PRD §5) |
| `COLUMNS` | `tables.py` | Table column order |
| `OUTPUT_ERROR_TARGET` | `tables.py` | 5 % of amplitude |

## Functions

### `__main__.py`

| Function | Does |
|---|---|
| `create_app()` | Dash app with layout and callbacks |
| `main(argv)` | Reads `--port`, `--debug`, runs the app |

### `layout.py`

| Function | Does |
|---|---|
| `upload_id(tab, log, kind)` | Upload key, e.g. `a-circle-ego`. Component id is `{"type": "upload", "index": key}` |
| `build_layout()` | Page: tab bar + tabs |
| `tab_a()`, `tab_d()` | Sidebar + panel of one tab |
| `placeholder_tab(label)` | "Not linked yet" tab |
| `table(rows)` | `tables` rows → html table; Status cell gets `pass` / `fail` class |
| `_sidebar(tab, run_label, groups)` | Upload groups + Run button `<tab>-run` |
| `_group(title, hint, children)` | One sidebar section |
| `_panel(tab, title, subtitle, n_plots, extra)` | Heading, `<tab>-error`, `<tab>-notice`, `<tab>-plot-<i>`, `<tab>-table`, then `extra` |
| `closed_loop_block()` | Tab (e) closed loop: upload `e-closed-file`, button `e-closed-run`, `e-closed-error`, `e-closed-plot-0/1` |
| `_pair(tab, log, title)` | ego + optional gt upload |
| `_upload(component_id, label)` | One csv upload box |

### `callbacks.py`

| Function | Does |
|---|---|
| `run_a(pairs, measured, reference)` | Run (a) → `TabOutput` |
| `run_d(pairs, reference)` | Run (d) → `TabOutput`, with the no-`T_req` notice |
| `run_closed_loop(upload)` | Tab (e) closed loop → `TabOutput`: `T_driver_model` + `T_EPS` plot, `lateral_offset` plot |
| `register(app)` | Wires both Run buttons and the file-name display |
| `_gt(gt, column)` | One gt column, or None |
| `_outputs(tab, n_plots)`, `_states(keys)` | Dash outputs / upload states of one tab |
| `_collect(keys, values)` | Callback values → upload key → `Upload` |
| `_show(out, n_plots)` | `TabOutput` → callback return values |

### `uploads.py`

| Function | Does |
|---|---|
| `to_path(upload, folder)` | Upload → file in the temp folder |
| `load_pair(ego, gt, folder)` | Upload pair → `log_loader.run.load` → `Log` |
| `read_parameters(path)` | `parameter, value` csv → dict |
| `read_closed_loop(path)` | Simulator closed-loop csv → dict of arrays (`CLOSED_LOOP_COLUMNS`) |

### `figures.py`

| Function | Does |
|---|---|
| `empty(message)` | Blank figure with a message |
| `circle_fit(fit)` | Tab (a): `δ` vs `a_y` samples + `K_us` line |
| `output_error(t, predicted, gt)` | Predicted vs gt, plus error |

### `tables.py`

| Function | Does |
|---|---|
| `nominal_rows(result, reference)` | Tab (a) table rows |
| `eps_rows(result, reference)` | Tab (d) table rows |
| `row(name, estimate, reference, target)` | One row: error %, tier, Pass/Fail |
| `output_error_row(label, predicted, gt)` | Output-error row, target 5 % of amplitude |
| `output_error_pct(predicted, gt)` | RMS error as % of gt amplitude |
| `_measured_row(name, value)`, `_fmt(value, spec)` | Measured row; number → text, None/NaN → "—" |

### Added to the estimators

| Function | File | Does |
|---|---|---|
| `from_table(table, name)` | `estimators/nominal/inputs.py` | M12 table → `EgoLog` |
| `from_table(table, name)` | `estimators/EPS/inputs.py` | M12 table → `EpsLog` |
