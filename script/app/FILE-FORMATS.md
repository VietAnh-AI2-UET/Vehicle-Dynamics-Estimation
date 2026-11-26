# UI file formats, M11

The app writes no files. It reads uploads only.

```
UPLOAD (per tab)                          GOES TO
(a)  circle / step / sweep  ego + gt ──► M12 → nominal.run.identify   (gt → plots only)
     measured parameters csv ─────────► nominal.inputs.load_measured
     reference parameters csv ────────► tables.py (error %, status)
(d)  step / sweep / ramp    ego + gt ──► M12 → EPS.run.identify       (gt → plots only)
     reference parameters csv ────────► tables.py
(e)  closed-loop result csv ──────────► uploads.read_closed_loop → figures.overlay
```

## Closed-loop result (tab (e))

The simulator's `<scenario>-closed-loop.csv`: `t, T_driver_model, T_EPS, lateral_offset`, SI. Format: `script/sim/FILE-FORMATS.md`.

## ego / gt logs

Raw logs, exactly what the simulator or the test vehicle writes. Format: `script/log_loader/FILE-FORMATS.md`. Required ego columns: `script/estimators/nominal/README.md`, `script/estimators/EPS/FILE-FORMATS.md`.

## Measured parameters (tab (a), required)

Same file the simulator writes as `vehicle-measured.csv`. Format: `script/estimators/nominal/README.md`.

## Reference parameters (optional)

```
parameter,value,source
Cf0,80000,simulator
K_us,0.0038,simulator
```

- Same shape as the simulator's `vehicle-reference.csv`.
- Names must match the estimate names: `Cf0`, `Cr0`, `K_us`, `Iz` for (a); `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`, `f_bw`, `delta_rate` for (d).
- SI units, like the estimates.
- A parameter with a reference gets Error % and Pass / Fail. Without one: "No reference".
