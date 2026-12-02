# Online evaluation functions

| Function | Does |
| --- | --- |
| `run.run(sim_dir, out_dir)` | Everything |
| `data.load_sim(sim_dir)` | Clean every scenario; measured, truth |
| `experiments.offline_baseline(sim)` | Offline (a) on ISO logs |
| `experiments.nominal_experiments(sim)` | Main drive, wrong `i_s0`, no offset, twist correction, excitation, wrong prior |
| `experiments.eps_experiments(sim)` | Batch prior, per-log fits, online fits, driver gate, control-law check |
| `experiments.run_nominal(label, sim, prior, names, offset, yaw_bias, config)` | One scored (a) run |
| `scoring.score_param(t, est, true, band)` | Final error, settle time, wobble |
| `scoring.eps_reference(segments, config)` | Reference `K_lat`, `u_fr`: same gates + TLS on clean simulator signals (used by UI tab (d)) |
| `writers.write_all(out_dir, sim, nominal, eps)` | Tables, report, figures |
