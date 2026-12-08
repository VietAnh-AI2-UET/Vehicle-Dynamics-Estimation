# UI file formats (M11)

The app writes no files. It only reads uploads.

| Upload | Tab | Format |
| --- | --- | --- |
| ego / gt logs | all | Raw logs; see `script/log_loader/FILE-FORMATS.md` |
| Measured parameters | (a), online | `vehicle-measured.csv`; see `script/estimators/online/nominal/README.md` |
| Nominal set | (a) prior, online override | `parameter,value` with `Cf0`, `Cr0`, optional `Iz` |
| Reference parameters | (a) | See below |
| gt + sim-truth of the segments | (d) | One multi-file box: `<scenario>-gt.csv`, `<scenario>-sim-truth.csv` per segment, matched by name |
| Simulator truth | online | `<scenario>-sim-truth.csv`; see `script/sim/FILE-FORMATS.md` |
| Handwheel calibration | (e) | `vehicle-handwheel.csv` from the simulator |
| Closed-loop result | (e) | `t, T_driver_model, T_EPS, lateral_offset` |

## Reference parameters (optional)

```
parameter,value,source
Cf0,80000,simulator
K_us,0.0038,simulator
```

- (d) has no reference file: its reference `K_lat`, `u_fr` is the same gates and TLS fit on the segments' clean simulator signals (true torque `T_EPS_ref`, true yaw rate, true hands-on flag).
- (a) scores `k` against `Cf0` ÷ prior `Cf0`, `i_s` against `steering_ratio`, and `delta_off` against `delta_off` (absolute error, since the true offset is usually 0). The simulator writes all of them. (d) has no reference: `K_lat` is compared with its ISO prior only.
- SI units.
- With a reference: error % and Pass/Fail. Without: "No reference".
