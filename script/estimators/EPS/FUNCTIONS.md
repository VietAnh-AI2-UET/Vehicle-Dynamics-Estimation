# EPS identification functions (d), M7

Main entry points. Helpers starting with `_` are private. SI units throughout. Tests: `tests/test_eps.py`.

## Call order

```
python -m script.estimators.EPS
└── run.run
    ├── inputs.load_log
    ├── run.identify              ← the UI calls this (after inputs.from_table)
    │   ├── inputs.input_signal      T_req or T_EPS
    │   ├── fit.fit_column           column values
    │   ├── actuator.measure_limits  f_bw, δ_rate
    │   └── column.simulate          predictions
    └── writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `EpsLog` | One cleaned EPS log |
| `ColumnParams` | `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d` |
| `ColumnFit` | Fitted values, uncertainty, fit error |
| `ActuatorLimits` | `f_bw`, `delta_rate` |
| `EpsResult` | Everything one run produces |

## Key functions

| Function | Does |
| --- | --- |
| `run.identify(step, sweep, ramp)` | Full run in memory → `EpsResult` |
| `run.run(...)` | Same, from and to files |
| `inputs.from_table(table, name)` | Cleaned table → `EpsLog` |
| `inputs.input_signal(logs)` | `"T_req"` if every log has it, else `"T_EPS"` |
| `fit.fit_column(logs, input_signal)` | Fit the column values |
| `column.simulate(params, log, input_signal)` | Predicted steering angle |
| `actuator.bandwidth(sweep, input_signal)` | `f_bw` from the sine sweep |
| `actuator.rate_limit(logs)` | `δ_rate` |
| `writers.write_all(out_dir, result)` | Write all files |
