# Simulator Architecture (M10)

The simulator is a standalone script, run outside the UI. It turns chosen conditions into the CSV files a test vehicle would produce, plus the answer files used for scoring.

## Folder layout

```
script/sim/
├── __main__.py      # entry point: python -m script.sim <config>
├── run.py           # main loop; passes data between modules, computes nothing
├── config.py        # the only file reader: yaml + 2 csv → Python objects; fails on missing fields
├── scenarios.py     # computes the driver's input at t (steering, target speed): closed loop (straight, circle) or open loop in time (step_steer, sine_sweep, slow_ramp)
├── closed_loop.py   # lane_keep loop: driver + EPS + column + vehicle every 10 ms (FR-S6)
├── driver.py        # driver model M8: two-point preview → wanted angle → arm torque
├── column.py        # 2-mass steering column: wheel, torsion bar, lower column (closed loop only)
├── lane.py          # lane centre line of lane_keep: straight, then a left curve
├── disturbance.py   # looks up conditions active at t (bank, biases, Cf_scale…), holds between rows, converts to SI
├── tyre.py          # computes lateral tyre force from slip angle (Pacejka)
├── vehicle.py       # solves the physics one 10 ms step forward → next true state, + tyre aligning torque
├── sensors.py       # generate ego signals from true states: + bias, gravity leak, noise, 50/25 Hz hold
├── eps.py           # EPS motor torque: backwards from the angle (open loop, hands off), or assist + lane-keeping stub (closed loop)
├── writers.py       # the only file writer: builds gt / sim-truth / closed-loop tables, renames, converts units, writes 5 or 6 files
└── configs/         # one yaml + one disturbance csv per scenario, plus vehicle-true.csv
```

## Data flow

```mermaid
flowchart LR
    CLI["python -m script.sim configs/circle.yaml"] --> MAIN["__main__.py<br/>read command line"]
    MAIN --> RUN["run.py<br/>main loop, passes data"]

    subgraph IN["configs/"]
        Y["circle.yaml"]
        V["vehicle-true.csv"]
        D["circle-disturbance.csv"]
    end
    Y --> CFG
    V --> CFG
    D --> CFG
    RUN --> CFG["config.py<br/>files → Python objects"]
    CFG -->|settings, vehicle, change points| RUN

    subgraph LOOP["Loop, every 10 ms"]
        SC["scenarios.py"]
        DI["disturbance.py"]
        VE["vehicle.py<br/>one physics step"]
        TY["tyre.py"]
        SC --> VE
        DI --> VE
        VE <--> TY
        VE -->|next true state| SC
    end
    RUN --> LOOP
    LOOP -->|all true states| EP["eps.py<br/>T_EPS from angle"]
    EP -->|states + T_EPS| SE["sensors.py"]
    SE -->|ego table| WR
    LOOP -->|all true states| WR["writers.py<br/>build gt / sim-truth, rename, convert units"]

    subgraph OUT["data/sim/circle/"]
        O1["circle-ego.csv"]
        O2["circle-gt.csv"]
        O3["circle-sim-truth.csv"]
        O4["vehicle-measured.csv"]
        O5["vehicle-reference.csv"]
    end
    WR --> O1
    WR --> O2
    WR --> O3
    WR --> O4
    WR --> O5
```

1. **Start:** `__main__.py` reads the command line and calls `run.py`.
2. **Read inputs:** `run.py` calls `config.py`, which reads `circle.yaml`, `vehicle-true.csv` and `circle-disturbance.csv`.
3. **Loop, every 10 ms** (run by `run.py`):
   - `scenarios.py`: compute steering and target speed at t
   - `disturbance.py`: checking conditions active at t
   - `vehicle.py`: calculate next true state, using `tyre.py` for tyre forces
   - the new state feeds the next step; `run.py` keeps every state
4. **After the loop:** `eps.py` puts the hands-off EPS motor torque into every state; `sensors.py` turns all true states into the ego table.
5. **Write outputs:** `writers.py` writes the 5 files into `data/sim/circle/`.

### Closed loop (`lane_keep`)

`run.py` hands the loop to `closed_loop.py`. The steering robot is replaced by a driver and a 2-mass column:

```mermaid
flowchart LR
    DR["driver.py<br/>preview → arm torque T_driver"] --> CO["column.py<br/>wheel ⇄ torsion bar ⇄ lower column"]
    EPS["eps.py<br/>assist·T_sens + lane-keeping stub, tau_d late"] --> CO
    CO -->|lower column angle| VE["vehicle.py"]
    VE -->|T_aligning| CO
    CO -->|T_sens| EPS
    VE -->|x, y, yaw| DR
    VE -->|lane offset| EPS
    LA["lane.py"] --> DR
    LA --> EPS
```

`writers.py` then also writes `lane_keep-closed-loop.csv`.

Only `config.py` reads files and only `writers.py` writes them.

## Rules

- **Conditions in, results out.** We choose the driving input, the vehicle and the disturbances. `vy`, `β` and `K_us` come from the physics and are never typed in.
- **Reproducible.** Same config and seed give identical files (FR-S5). Only `sensors.py` uses the random generator.
- **Real format.** `ego` and `gt` match the test-vehicle signal list exactly (FR-S4, FR-S7). Simulator-only values go in `sim-truth`, never as extra `ego` or `gt` columns.

## Inputs and outputs

| Input | Content |
|---|---|
| `<scenario>.yaml` | Seed, step, duration, driving input, sensor noise, optional outputs (`c0`/`c1`, `T_req`); `lane_keep` also `driver:` (M8) and `eps:` |
| `vehicle-true.csv` | Full true vehicle: `m`, `Iz`, `lf`, `lr`, `steering_ratio`, `Cf`, `Cr`, Pacejka, roll stiffness, track, wheel radius, gear ratio, EPS column `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`, steering wheel `J_sw`, `B_sw`, `T_fric_sw`, torsion bar `k_tbar`, tyre `trail_m` |
| `<scenario>-disturbance.csv` | Change points over time: bank, grade, biases, `Cf_scale`, `Cr_scale`, `m_add_kg`, `hands_on` |

| Output | Content | Used by |
|---|---|---|
| `<scenario>-ego.csv` | `t` + 42 production signals, with bias and noise | Estimators (the only file they read) |
| `<scenario>-gt.csv` | `t` + 19 ego-related reference signals, no noise | M12, scoring |
| `<scenario>-sim-truth.csv` | `t` + `_ref` answers in SI: `beta_ref`, `vy_ref`, `bank_ref`, `grade_ref`, `b_r_ref`, `b_ax_ref`, `b_ay_ref`; steering torques `T_sens_ref`, `T_EPS_ref`, `T_aligning_ref`, `T_driver_ref`, `hands_on_ref` | Scoring, simulator only |
| `<scenario>-closed-loop.csv` | `t, T_driver_model, T_EPS, lateral_offset`. Closed-loop scenarios only | Tab (e) |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` | Tab (a) input |
| `vehicle-reference.csv` | `Cf0`, `Cr0`, `Iz`, `K_us`; `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`; `J_sw`, `B_sw`, `T_fric_sw`, `k_tbar`, `trail_m` | Tab (a), (d) scoring; M9 (steering wheel part) |

Full column lists: see the CSV formats section in [FILE-FORMATS.md](FILE-FORMATS.md).

## Roadmap

| Week | Adds |
|---|---|
| 1 | `straight` and `circle` scenarios, constant biases, roll and bank |
| 2 | `step_steer` and `sine_sweep` (ISO 7401, done); `slow_ramp` and hands-off EPS torques by inverse dynamics (`eps.py`, done); lane change, long straight, mixed drive; all faults of FR-S2 |
| 3 | 2-mass column and driver model on the same column, closed loop `lane_keep`, closed-loop result file (FR-S6) (done). Open-loop scenarios keep the 1-mass `eps.py`, so tab (d) is unchanged |

The EPS model is shared with tab (d) identification, so it goes in a shared models folder, not in `script/sim/`. `vehicle.py` and `tyre.py` may move there when M1 starts reusing them in Week 2.
