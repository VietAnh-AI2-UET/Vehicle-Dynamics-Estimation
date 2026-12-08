# Online EPS functions (d)

Helpers starting with `_` are private. SI units. Tests: `tests/test_online_eps.py`.

## Call order

```
python -m script.estimators.online.EPS
└── run.run
    ├── inputs.load_log, inputs.load_prior
    ├── run.identify_prior          ← batch, from ISO logs
    │   └── prior.fit_prior         → points.sample_points, tls.fit_line, tls.lat_params
    ├── run.identify                ← the UI will call this (after inputs.from_table)
    │   └── learner.run_drive       → points.sample_points, buckets.Buckets, tls.fit_line
    └── writers.write_prior, writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `EpsOnlineLog` | One segment: `t`, `v`, `r`, `delta_sw_dot`, `T_EPS`, `T_sens`, optional `T_req`, `T_driver_ecu`, `roll` |
| `EpsOnlineConfig` | Every tunable value (incl. `t_max`) |
| `SamplePoints` | `a_lat`, `u` and gate flags per sample |
| `LineFit` | TLS slope, intercept, spread |
| `LatPrior` | `K_lat0`, `u_fr0` |
| `PriorFit` | Batch prior + points per log |
| `EpsTrace` | Per-sample columns + accepted points |
| `EpsOnlineResult` | Trace, first-fit time, warnings |

## Key functions

| Function | Does |
| --- | --- |
| `run.identify(segments, prior, config, driver_gate)` | Online fit in memory |
| `run.identify_prior(logs, config)` | Batch prior in memory |
| `run.run(drive_paths, step, sweep, ramp, prior_path, config_path, out_dir)` | Same, files |
| `tls.fit_line(a_lat, u, u_scale)` | TLS line |
| `tls.lat_params(line, friction_factor)` | `K_lat`, `u_fr` |
| `tls.control_u(a_lat_des, K_lat, u_fr)` | Feed-forward law |
| `points.sample_points(log, input_signal, config)` | Points and gates |
| `buckets.Buckets.add / ready / points` | Point store |
