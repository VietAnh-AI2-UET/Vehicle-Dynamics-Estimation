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

Files are written to `data/sim/<scenario>/`, e.g. `data/sim/circle/`:

```
<scenario>-ego.csv        what the ECU sees (estimators read only this)
<scenario>-gt.csv         reference instrument signals
<scenario>-sim-truth.csv  answers for scoring (simulator only)
vehicle-measured.csv      m, lf, lr, steering_ratio → tab (a) input
vehicle-reference.csv     Cf0, Cr0, Iz, K_us → tab (a) scoring
                          J_c, B_c, k_tb, T_fric, tau_d → tab (d) scoring
```

Same config and seed always give identical files.

## Make a new scenario
You need 3 file:
- `script/sim/configs/<scenario>.YAML`
- `script/sim/configs/<scenario>-disturbance.csv`
- `script/sim/configs/vehicle-true.csv`

See `ARCHITECTURE.md` for the module layout and data flow.
