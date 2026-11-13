# Nominal identification functions (a), M1

Every class and function in `script/estimators/nominal/`. Names starting with `_` are private to their file. Tests: `tests/test_nominal.py` (synthetic logs, known truth).

Units are SI everywhere (rad, rad/s, m/s, m/s², N/rad, kg·m²). The input logs are already SI, because M12 cleaned them.

## Call order

```
__main__.main
└── run.run                           (from files)
    ├── inputs.load_measured          → MeasuredParams
    ├── inputs.load_log  ×3           → EgoLog or None per manoeuvre
    ├── run.identify                  (from objects; the UI calls this directly, after inputs.from_table)
    │   ├── circle.fit_circle         → CircleResult        if circle given
    │   ├── transient.fit_transient   → TransientResult     if step / sweep given
    │   │   └── bicycle.simulate      (inside the least-squares loop)
    │   ├── run._build_nominal_set    → NominalSet
    │   └── run._predict_all          → Prediction per log  (bicycle.simulate)
    └── writers.write_all             → nominal-set.csv, fit-report.csv, <name>-predicted.csv
```

## Classes

| Class | File | What it holds |
|---|---|---|
| `EgoLog` | `inputs.py` | The 5 columns (a) reads from one cleaned ego log: `t`, `delta_sw`, `a_y`, `r`, `v`, plus the manoeuvre name |
| `MeasuredParams` | `inputs.py` | `m`, `lf`, `lr`, `steering_ratio`, optional `Iz`; property `wheelbase` |
| `BicycleParams` | `bicycle.py` | Full linear bicycle parameter set: `m`, `Iz`, `lf`, `lr`, `Cf`, `Cr`, `steering_ratio` |
| `Prediction` | `bicycle.py` | Model output for one log: `t`, `r`, `vy`, `a_y` |
| `CircleResult` | `circle.py` | `K_us`, its std, intercept, residual, the samples for the plot, FR-A6 warning |
| `TransientResult` | `transient.py` | `Cf0`, `Cr0`, `Iz`, whether `Iz` was estimated, std, residuals, fitted offsets `b_r`, `b_ay` |
| `NominalSet` | `run.py` | Final `Cf0`, `Cr0`, `K_us`, `Iz` (None when no log can give it), `Iz_measured` flag |
| `NominalResult` | `run.py` | Everything one run produces: measured params, nominal set, both fit results, predictions |

## Constants

| Constant | File | Meaning |
|---|---|---|
| `REQUIRED_COLUMNS` | `inputs.py` | `t`, `delta_sw`, `a_y`, `r`, `v`, which every log must have |
| `REQUIRED_MEASURED` | `inputs.py` | `m`, `lf`, `lr`, `steering_ratio`, which the measured file must have |
| `RATIO_TOLERANCE` | `circle.py` | FR-A6 warning threshold (fraction) |
| `SMOOTH_WINDOW_S`, `MAX_DELTA_SW_RATE`, `MAX_V_RATE`, `MAX_R_RATE`, `MIN_SPEED` | `circle.py` | Steady-state detection: smoothing window and the largest rates still counted as steady |
| `MIN_SAMPLES` | `circle.py` | Fewest steady-state samples a circle fit accepts |
| `LOW_SPEED_FRACTION` | `circle.py` | FR-A6 uses this lowest-speed fraction of the steady samples |
| `V_MIN` | `bicycle.py` | Speed floor for the slip angles (m/s) |
| `THETA_NAMES` | `transient.py` | Order of the unknowns: `Cf0`, `Cr0`, `b_r`, `b_ay`, then `Iz` when not measured |
| `DEFAULT_OUT_DIR` | `run.py` | `data/nominal` |

## Functions

### `__main__.py`

| Function | What it does |
|---|---|
| `parse_args(argv)` | Reads the command line: `--measured` (required), `--circle`, `--step`, `--sweep`, `--out` |
| `main(argv)` | Runs (a) from the command line and returns the exit code |

### `run.py`

| Function | What it does |
|---|---|
| `run(measured_path, circle_path, step_path, sweep_path, out_dir)` | Runs everything from files: read, identify, write. Returns the written paths |
| `identify(measured, circle, step, sweep)` | Runs everything from objects in memory. This is the entry point the UI calls |
| `_build_nominal_set(measured, circle, transient)` | Picks each nominal value from the fit that can give it (`K_us` from the circle, else from `Cf0`/`Cr0`; `Iz` from the measured file, else from the fit) |
| `_to_bicycle_params(measured, nominal)` | Merges measured and nominal values into `BicycleParams`; None if something is missing |
| `_predict_all(params, logs)` | Runs the final model on every log for the output-error panel |

### `inputs.py`

| Function | What it does |
|---|---|
| `load_measured(path)` | Reads the measured parameters file; a missing required row stops the run (FR-A5) |
| `load_log(path, name)` | Reads one cleaned ego log, keeping only the 5 needed columns; returns None when no path is given |
| `from_table(table, name)` | Same, from an M12 table in memory (UI path) |
| `MeasuredParams.wheelbase` | `L = lf + lr` |
| `_check_present(found, required, source)` | Raises one error that lists every missing column or row |

### `circle.py`

| Function | What it does |
|---|---|
| `fit_circle(log, measured)` | FR-A1: fits `δ = L / R + K_us · a_y` on steady-state samples and returns `K_us` with its fit quality |
| `check_steering_ratio(log, measured, mask)` | FR-A6: compares `δ_sw / i_s` with `L / R` at low speed; warns only, never changes the measured value |
| `_steady_state_mask(log)` | Marks samples where steering and speed are nearly constant |
| `_fit_line(x, y)` | Least-squares line: slope, intercept, slope std, residual RMS |

### `bicycle.py`

| Function | What it does |
|---|---|
| `simulate(params, log)` | Runs the linear bicycle model on the log's `delta_sw` and `v`, giving predicted `r`, `vy`, `a_y` |
| `derivatives(vy, r, delta, v, params)` | `vy_dot`, `r_dot` of the linear bicycle model |
| `lateral_acceleration(vy, r, delta, v, params)` | `a_y = (Fyf + Fyr) / m` |
| `understeer_gradient(params)` | `K_us = m / L · (lr / Cf − lf / Cr)` |
| `_axle_forces(vy, r, delta, v, params)` | Slip angles → linear axle forces `Fyf`, `Fyr` |

### `transient.py`

| Function | What it does |
|---|---|
| `fit_transient(logs, measured)` | FR-A2: fits `Cf0`, `Cr0` (+ `Iz` if not measured) and the `b_r`, `b_ay` offsets to all step and sweep logs together |
| `_residuals(theta, logs, measured)` | Stacked, normalised `r` and `a_y` residuals; the least-squares cost |
| `_unpack(theta, measured)` | Splits the unknown vector into `BicycleParams` and offsets |
| `_initial_guess(measured)` | Starting values from typical passenger-car numbers |
| `_uncertainty(jacobian, residuals)` | Parameter std from the fit Jacobian (FR-A4) |

### `writers.py`

| Function | What it does |
|---|---|
| `write_all(out_dir, result)` | Writes every output file of one run |
| `write_nominal_set(nominal, path)` | `nominal-set.csv` (`parameter, value`); leaves out missing values |
| `write_fit_report(result, path)` | `fit-report.csv` (`parameter, value, std, residual_rms, note`) |
| `write_prediction(prediction, path)` | `<name>-predicted.csv` (`t, r_pred, vy_pred, ay_pred`) |
| `_write_csv(header, rows, path)` | Writes a header and rows to csv |
