# EPS identification functions (d), M7

Every class and function in `script/estimators/EPS/`. `_name` = private to its file. SI units everywhere. Tests: `tests/test_eps.py`.

## Call order

```
__main__.main
└── run.run
    ├── inputs.load_log ×3        → EpsLog or None
    ├── run.identify              (the UI calls this directly, after inputs.from_table)
    │   ├── inputs.input_signal   → "T_req" or "T_EPS"
    │   ├── fit.fit_column        → ColumnFit       (column.simulate inside)
    │   ├── actuator.measure_limits → ActuatorLimits
    │   └── column.simulate ×n    → Prediction per log
    └── writers.write_all         → data/eps/*.csv
```

## Classes

| Class | File | Holds |
|---|---|---|
| `EpsLog` | `inputs.py` | `t`, `delta_sw`, `delta_sw_dot`, `T_sens`, `T_EPS`, `v`, optional `T_req`, manoeuvre name |
| `ColumnParams` | `column.py` | `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d` |
| `Prediction` | `column.py` | `t`, predicted `delta_sw` for one log |
| `ColumnFit` | `fit.py` | `ColumnParams`, std per parameter, residual RMS per log |
| `ActuatorLimits` | `actuator.py` | `f_bw`, `delta_rate` (None when no log gives it) |
| `EpsResult` | `run.py` | Input signal, `ColumnFit`, `ActuatorLimits`, predictions |

## Constants

| Constant | File | Meaning |
|---|---|---|
| `REQUIRED_COLUMNS` | `inputs.py` | Columns every log must have |
| `OPTIONAL_COLUMNS` | `inputs.py` | `T_req` |
| `STICK_SPEED` | `column.py` | Below this speed friction sticks |
| `THETA_NAMES` | `fit.py` | Order of the unknowns |
| `BANDWIDTH_DROP_DB` | `actuator.py` | Gain drop that defines `f_bw` (−3 dB) |
| `MIN_COHERENCE` | `actuator.py` | Frequency bins below this coherence are skipped |
| `DEFAULT_OUT_DIR` | `run.py` | `data/eps` |

## Functions

### `__main__.py`

| Function | Does |
|---|---|
| `parse_args(argv)` | Reads `--step`, `--sweep`, `--ramp`, `--out` |
| `main(argv)` | Runs (d) from the CLI, returns exit code |

### `run.py`

| Function | Does |
|---|---|
| `run(step_path, sweep_path, ramp_path, out_dir)` | Read, identify, write. Returns written paths |
| `identify(step, sweep, ramp)` | Same, from objects in memory. UI entry point |

### `inputs.py`

| Function | Does |
|---|---|
| `load_log(path, name)` | Reads one cleaned log; None if no path; error naming any missing column |
| `from_table(table, name)` | Required columns present, no NaN → `EpsLog`. `load_log` reads the csv, then calls this |
| `input_signal(logs)` | `"T_req"` if every log has it, else `"T_EPS"` |

### `column.py`

| Function | Does |
|---|---|
| `simulate(params, log, input_signal)` | Runs the column on the log's input torque → predicted `delta_sw` |
| `derivatives(delta, delta_dot, T_in, T_sens, params)` | `(δ̇, δ̈)` of the model |
| `friction(delta_dot, T_net, params)` | Coulomb friction, stick below `STICK_SPEED` |

### `fit.py`

| Function | Does |
|---|---|
| `fit_column(logs, input_signal)` | Least squares on all logs together → `ColumnFit` |
| `_residuals(theta, logs, input_signal)` | Predicted − measured `delta_sw`, all logs stacked |
| `_initial_guess()` | Typical passenger-car column values |

### `actuator.py`

| Function | Does |
|---|---|
| `measure_limits(sweep, logs, input_signal)` | Calls the two below |
| `bandwidth(sweep, input_signal)` | `f_bw`: first −3 dB crossing of angle / torque on coherent bins; None if no crossing |
| `rate_limit(logs)` | `δ_rate`: max \|`delta_sw_dot`\| |

### `writers.py`

| Function | Does |
|---|---|
| `write_all(out_dir, result)` | Writes every file, returns paths |
| `write_parameters(result, path)` | `eps-parameters.csv` |
| `write_fit_report(result, path)` | `fit-report.csv` |
| `write_prediction(prediction, path)` | `<name>-predicted.csv` |
| `_write_csv(header, rows, path)` | Header + rows to csv |
