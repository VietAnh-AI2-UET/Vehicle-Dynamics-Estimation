# Online (a) and (d) functions

Main entry points per folder. Details in each folder's `FUNCTIONS.md`.

| Function | Does |
| --- | --- |
| `nominal.run.identify(measured, prior, segments, config, yaw_bias)` | Online (a) in memory → trace + summary |
| `nominal.run.run(measured_path, drive_paths, ...)` | Same, from and to files |
| `nominal.prior.build_prior(measured, nominal_set, Cf0, Cr0)` | Fixed values and start values, with the Iz fallback chain |
| `EPS.run.identify(segments, prior, config)` | Online (d) in memory → trace + points |
| `EPS.run.identify_prior(logs, config)` | Batch `K_lat0`, `u_fr0` from ISO logs |
| `EPS.run.run(drive_paths, step, sweep, ramp, prior_path, ...)` | Same, from and to files |
| `evaluate.run.run(sim_dir, out_dir)` | Every experiment on simulator data |
| `common.config.load(cls, path)` | Defaults + JSON overrides |
