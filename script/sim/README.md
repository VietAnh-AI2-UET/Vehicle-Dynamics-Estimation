# Simulator (M10)

Generates synthetic test-vehicle logs for the Vehicle Dynamics Estimation prototype.

## Run

```bash
python -m script.sim script/sim/configs/<scenario>.yaml
```

Scenarios in `configs/`:

| Config | Test |
|---|---|
| `straight.yaml` | Straight line |
| `circle.yaml` | ISO 4138 constant radius |
| `step_steer.yaml` | ISO 7401 step-steer |
| `sine_sweep.yaml` | ISO 7401 sine sweep |
| `slow_ramp.yaml` | EPS slow ramp (tab (d)) |
| `lane_keep.yaml` | Closed loop: driver model + EPS + vehicle keep a lane (tab (e), AC-10) |

Files are written to `data/sim/<scenario>/`, e.g. `data/sim/circle/`:

```
<scenario>-ego.csv        what the ECU sees (estimators read only this)
<scenario>-gt.csv         reference instrument signals
<scenario>-sim-truth.csv  answers for scoring (simulator only), incl. T_sens, T_EPS, T_aligning, T_driver, hands_on
vehicle-measured.csv      m, lf, lr, steering_ratio → tab (a) input
vehicle-reference.csv     Cf0, Cr0, Iz, K_us → tab (a) scoring
                          J_c, B_c, k_tb, T_fric, tau_d → tab (d) scoring
                          J_sw, B_sw, T_fric_sw, k_tbar, trail_m → steering wheel part, for M9
lane_keep-closed-loop.csv t, T_driver_model, T_EPS, lateral_offset (lane_keep only)
vehicle-handwheel.csv    versioned SI steering calibration (closed loop only, M9 input)
```

Same config and seed always give identical files.

## Make a new scenario
You need 3 file:
- `script/sim/configs/<scenario>.YAML`
- `script/sim/configs/<scenario>-disturbance.csv`
- `script/sim/configs/vehicle-true.csv`

See `ARCHITECTURE.md` for the module layout and data flow.
