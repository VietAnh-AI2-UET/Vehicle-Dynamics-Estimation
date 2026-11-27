# UI functions (M11)

Main entry points. Helpers starting with `_` are private. Tests: `tests/test_app.py` and the `tests/test_*_ui.py` files.

## Call order

```
python -m script.app
└── create_app
    ├── layout.build_layout
    └── callbacks.register
        ├── Run simulator      → simulator_run.run_all
        ├── Run (a)            → callbacks.run_a
        ├── Run (d)            → callbacks.run_d
        ├── Run online         → online.run_online
        └── Show closed loop   → callbacks.run_closed_loop
```

## Key functions

| Function | Does |
| --- | --- |
| `callbacks.run_a(pairs, measured, reference)` | Run (a) → plots, rows, notices |
| `callbacks.run_d(pairs, reference)` | Run (d), with the no-`T_req` notice |
| `callbacks.run_closed_loop(upload)` | Plot the simulator's closed-loop file |
| `simulator_run.run_all(out_root)` | Run every scenario config, slow inputs on; one failure doesn't stop the rest |
| `online.run_online(...)` | Run the selected online backend for (b), (c), (e) |
| `slow_upload.run_uploaded_slow(...)` | Run the (c) slow-parameter code in a separate process |
| `uploads.load_pair(ego, gt, folder)` | Upload pair → Log Loader → `Log` |
| `uploads.read_parameters(path)` | `parameter,value` CSV → dict |
| `figures.estimate_vs_ref`, `figures.output_error`, `figures.overlay` | Main plot types |
| `tables.nominal_rows`, `tables.eps_rows`, `tables.row` | Table rows with error % and tier |

## Constants

| Constant | File | Meaning |
| --- | --- | --- |
| `ONLINE_BACKENDS` | `layout.py` | Backend choices in Sidebar O |
| `NOMINAL_TARGETS`, `EPS_TARGETS` | `tables.py` | Target error % per parameter (PRD section 3) |
| `OUTPUT_ERROR_TARGET` | `tables.py` | 5% of amplitude |
