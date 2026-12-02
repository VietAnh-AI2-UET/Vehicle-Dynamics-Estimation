# UI functions (M11)

Main entry points. Helpers starting with `_` are private. Tests: `tests/test_app.py` and the `tests/test_*_ui.py` files.

## Call order

```
python -m script.app
└── create_app
    ├── layout.build_layout
    └── callbacks.register
        ├── Run simulator      → simulator_run.run_all
        ├── Run online (a)     → callbacks.run_a → online.nominal.run.identify
        ├── Run online (d)     → callbacks.run_d → online.EPS.run.identify_prior, identify
        ├── Run online         → online.run_online
        └── Show closed loop   → callbacks.run_closed_loop
```

## Key functions

| Function | Does |
| --- | --- |
| `callbacks.run_a(segments, measured, nominal, reference, Cf0, Cr0, k_tbar)` | Online (a) → traces, yaw-rate check, rows, start values for O |
| `callbacks.run_d(segments, iso, t_max, min_points, band_pct, refs)` | Online (d) → cloud, K_lat / u_fr traces, rows scored against the clean-signal reference, notices |
| `callbacks.run_closed_loop(upload)` | Plot the simulator's closed-loop file |
| `simulator_run.run_all(out_root)` | Run every scenario config, slow inputs on; one failure doesn't stop the rest |
| `online.run_online(...)` | Run the selected online backend for (b), (c), (e) |
| `slow_upload.run_uploaded_slow(...)` | Run the (c) slow-parameter code in a separate process |
| `uploads.load_pair(ego, gt, folder)` | Upload pair → Log Loader → `Log` |
| `uploads.read_parameters(path)` | `parameter,value` CSV → dict |
| `figures.estimate_vs_ref`, `figures.output_error`, `figures.overlay`, `figures.traces`, `figures.torque_cloud` | Main plot types |
| `tables.nominal_online_rows`, `tables.eps_online_rows`, `tables.row` | Table rows with error % and tier |

## Constants

| Constant | File | Meaning |
| --- | --- | --- |
| `ONLINE_BACKENDS` | `layout.py` | Backend choices in Sidebar O |
| `SEGMENTS`, `D_ISO_LOGS`, `A_NUMBERS`, `D_NUMBERS` | `layout.py` | Upload slots and number boxes of tabs (a), (d) |
| `ONLINE_A_TARGETS` | `tables.py` | Tab (a) Pass/Fail limits: k ≤ 10 % (PRD, via Cf0), i_s ≤ 5 %, delta_off ≤ 0.0015 rad (proposed) |
| `ONLINE_D_TARGETS` | `tables.py` | Tab (d) Pass/Fail limits: K_lat ≤ 10 %, u_fr ≤ 30 % (proposed) |
| `OUTPUT_ERROR_TARGET` | `tables.py` | 5% of amplitude |
