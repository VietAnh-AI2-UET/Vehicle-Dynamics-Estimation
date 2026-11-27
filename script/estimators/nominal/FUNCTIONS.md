# Nominal identification functions (a), M1

Main entry points. Helpers starting with `_` are private. SI units throughout. Tests: `tests/test_nominal.py`.

## Call order

```
python -m script.estimators.nominal
└── run.run
    ├── inputs.load_measured, inputs.load_log
    ├── run.identify                ← the UI calls this (after inputs.from_table)
    │   ├── circle.fit_circle          if circle given
    │   ├── transient.fit_transient    if step / sweep given
    │   └── bicycle.simulate           predictions
    └── writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `EgoLog` | The 5 columns (a) reads from one log |
| `MeasuredParams` | `m`, `lf`, `lr`, `steering_ratio`, optional `Iz` |
| `NominalSet` | Final `Cf0`, `Cr0`, `K_us`, `Iz` |
| `NominalResult` | Everything one run produces |

## Key functions

| Function | Does |
| --- | --- |
| `run.identify(measured, circle, step, sweep)` | Full run in memory → `NominalResult` |
| `run.run(...)` | Same, from and to files |
| `inputs.load_measured(path)` | Read measured file; missing row stops the run |
| `inputs.from_table(table, name)` | Cleaned table → `EgoLog` |
| `circle.fit_circle(log, measured)` | `K_us` from the circle |
| `circle.check_steering_ratio(...)` | Steering-ratio warning (FR-A6) |
| `transient.fit_transient(logs, measured)` | `Cf0`, `Cr0`, `Iz` from step / sweep |
| `bicycle.simulate(params, log)` | Predicted yaw rate, `vy`, `a_y` |
| `writers.write_all(out_dir, result)` | Write all files |
