# UI file formats (M11)

The app writes no files. It only reads uploads.

| Upload | Tab | Format |
| --- | --- | --- |
| ego / gt logs | all | Raw logs; see `script/log_loader/FILE-FORMATS.md` |
| Measured parameters | (a), online | `vehicle-measured.csv`; see `script/estimators/nominal/README.md` |
| Nominal set (override) | online | `parameter,value` with `Cf0`, `Cr0`, `Iz` |
| Reference parameters | (a), (d) | See below |
| Simulator truth | online | `<scenario>-sim-truth.csv`; see `script/sim/FILE-FORMATS.md` |
| Handwheel calibration | (e) | `vehicle-handwheel.csv` from the simulator |
| Closed-loop result | (e) | `t, T_driver_model, T_EPS, lateral_offset` |

## Reference parameters (optional)

```
parameter,value,source
Cf0,80000,simulator
K_us,0.0038,simulator
```

- Names match the estimates: `Cf0`, `Cr0`, `K_us`, `Iz` for (a); `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`, `f_bw`, `delta_rate` for (d).
- SI units.
- With a reference: error % and Pass/Fail. Without: "No reference".
