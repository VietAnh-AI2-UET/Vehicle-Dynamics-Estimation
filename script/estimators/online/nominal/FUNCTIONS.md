# Online nominal functions (a)

Helpers starting with `_` are private. SI units. Tests: `tests/test_online_nominal.py`.

## Call order

```
python -m script.estimators.online.nominal
└── run.run
    ├── inputs.load_measured, inputs.load_nominal_set, inputs.load_log
    ├── prior.build_prior
    ├── run.identify                ← the UI will call this (after inputs.from_table)
    │   ├── ekf.CarEkf
    │   ├── trace.run_drive         → CarEkf.start_segment, CarEkf.step per sample
    │   └── trace.summarise
    └── writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `OnlineLog` | One drive segment: `t`, `delta_sw`, `r`, `v`, `a_y`, optional `T_sens` |
| `NominalPrior` | `m`, `lf`, `lr`, `i_s0`, `Iz`, `Cf0`, `Cr0`, Iz source, warnings |
| `NominalOnlineConfig` | Every tunable value |
| `NominalTrace` | Per-sample columns |
| `NominalSummary` | Final values, std, settle times, `K_us`, gyro offset |
| `NominalOnlineResult` | All of the above |

## Key functions

| Function | Does |
| --- | --- |
| `run.identify(measured, prior, segments, config, yaw_bias)` | Whole drive in memory |
| `run.run(measured_path, drive_paths, nominal_set_path, Cf0, Cr0, config_path, out_dir, yaw_bias)` | Same, files |
| `prior.build_prior(measured, nominal_set, Cf0, Cr0)` | Prior with the Iz fallback chain |
| `ekf.CarEkf.step(t, delta_sw, v, r, a_y)` | One sample |
| `ekf.jacobian(x, delta_sw, v, prior)` | Model Jacobian |
| `trace.run_drive(ekf, segments)` | All samples, in order |
| `trace.summarise(trace, prior, config)` | Summary |
| `trace.settle_time(t, ok)` | First time from which `ok` stays true |
| `writers.write_all(out_dir, result)` | Trace + summary files |
