# Simulator Architecture (M10)

The simulator is a standalone script, run outside the UI. It turns chosen conditions into the CSV files a test vehicle would produce, plus the answer files used for scoring.

## Folder layout

```
script/sim/
├── __main__.py      # entry point: python -m script.sim <config>
├── run.py           # wires the modules together
├── config.py        # reads <scenario>.yaml, vehicle-true.csv, <scenario>-disturbance.csv; fails on missing fields
├── scenarios.py     # driving input at time t: steering wheel angle, target speed
├── disturbance.py   # conditions at time t: bank, grade, sensor biases, Cf/Cr scale, added mass, hand torque
├── tyre.py          # Pacejka: slip angle → lateral force
├── vehicle.py       # bicycle + roll + bank: true state every 10 ms
├── sensors.py       # true state → 42 ego columns (bias, gravity leak, noise, 50/25 Hz hold)
├── writers.py       # writes gt, ego, sim-truth, measured, reference files
└── configs/         # one yaml + one disturbance csv per scenario, plus vehicle-true.csv
```

## Data flow

```
config.py ──► scenarios.py ──► vehicle.py ◄── tyre.py
              (steering,          │   ▲
               speed)             │   └── disturbance.py (bank, Cf_scale… at t)
                                  ▼
                              true state
                                  │
              ┌───────────────────┼──────────────────┐
              ▼                   ▼                  ▼
         writers: gt      sensors.py → ego     writers: sim-truth
```

1. `config.py` loads the three inputs and checks them.
2. `scenarios.py` says how the car is driven at time t.
3. `disturbance.py` says which conditions are active at time t. Values hold between change points.
4. `vehicle.py` uses `tyre.py` to step the physics and returns the true state.
5. `sensors.py` turns the true state into ego signals. All bias and noise live here.
6. `writers.py` writes the five output files with the real column names and units.

## Rules

- **Conditions in, results out.** We choose the driving input, the vehicle and the disturbances. `vy`, `β` and `K_us` come from the physics and are never typed in.
- **Reproducible.** Same config and seed give identical files (FR-S5). Only `sensors.py` uses the random generator.
- **Real format.** `ego` and `gt` match the test-vehicle signal list exactly (FR-S4, FR-S7). Simulator-only values go in `sim-truth`, never as extra `ego` or `gt` columns.

## Inputs and outputs

| Input | Content |
|---|---|
| `<scenario>.yaml` | Seed, step, duration, driving input, sensor noise, optional outputs (`c0`/`c1`, `T_req`) |
| `vehicle-true.csv` | Full true vehicle: `m`, `Iz`, `lf`, `lr`, `steering_ratio`, `Cf`, `Cr`, Pacejka, roll stiffness, track, wheel radius, gear ratio |
| `<scenario>-disturbance.csv` | Change points over time: bank, grade, biases, `Cf_scale`, `Cr_scale`, `m_add_kg`, `T_hands_Nm` |

| Output | Content | Used by |
|---|---|---|
| `<scenario>-ego.csv` | `t` + 42 production signals, with bias and noise | Estimators (the only file they read) |
| `<scenario>-gt.csv` | `t` + 19 ego-related reference signals, no noise | M12, scoring |
| `<scenario>-sim-truth.csv` | `t` + `_ref` answers in SI: `beta_ref`, `vy_ref`, `bank_ref`, `grade_ref`, `b_r_ref`, `b_ax_ref`, `b_ay_ref` (more from Week 2) | Scoring, simulator only |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` | Tab (a) input |
| `vehicle-reference.csv` | `Cf0`, `Cr0`, `Iz`, `K_us` | Tab (a) scoring |

Full column lists: see the CSV formats section in `docs/week1-A-task.md`.

## Roadmap

| Week | Adds |
|---|---|
| 1 | `straight` and `circle` scenarios, constant biases, roll and bank |
| 2 | Step-steer, sine sweep, EPS hands-off, lane change, long straight, mixed drive; all faults of FR-S2 |
| 3 | EPS column and driver model on the same column, closed loop, closed-loop result file (FR-S6) |

The EPS model is shared with tab (d) identification, so it goes in a shared models folder, not in `script/sim/`. `vehicle.py` and `tyre.py` may move there when M1 starts reusing them in Week 2.
