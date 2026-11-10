# Simulator Architecture (M10)

The simulator is a standalone script, run outside the UI. It turns chosen conditions into the CSV files a test vehicle would produce, plus the answer files used for scoring.

## Folder layout

```
script/sim/
├── __main__.py      # entry point: python -m script.sim <config>
├── run.py           # main loop; passes data between modules, computes nothing
├── config.py        # the only file reader: yaml + 2 csv → Python objects; fails on missing fields
├── scenarios.py     # computes the driver's input at t (steering, target speed) from scenario settings + current state
├── disturbance.py   # looks up conditions active at t (bank, biases, Cf_scale…), holds between rows, converts to SI
├── tyre.py          # computes lateral tyre force from slip angle (Pacejka)
├── vehicle.py       # solves the physics one 10 ms step forward → next true state
├── sensors.py       # computes ego signals from true states: + bias, gravity leak, noise, 50/25 Hz hold
├── writers.py       # the only file writer: builds gt / sim-truth tables, renames, converts units, writes 5 files
└── configs/         # one yaml + one disturbance csv per scenario, plus vehicle-true.csv
```

## Data flow

```mermaid
flowchart TD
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
        SC["scenarios.py<br/>t, state → δ_sw, v_target"]
        DI["disturbance.py<br/>t → bank, biases, Cf_scale… in SI"]
        VE["vehicle.py<br/>one physics step"]
        TY["tyre.py<br/>slip angle → lateral force"]
        SC --> VE
        DI --> VE
        VE <--> TY
        VE -->|next true state| SC
    end
    RUN --> LOOP
    LOOP -->|all true states| SE["sensors.py<br/>+ bias, gravity leak, noise, 50/25 Hz hold"]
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

1. `__main__.py` reads the command line and calls `run.py`.
2. `run.py` owns the loop and passes data between modules. It computes nothing itself.
3. `config.py` is the only module that reads input files. It turns them into Python objects and fails on missing fields.
4. Each 10 ms step:
   - `scenarios.py` computes how the driver steers and how fast to go. For `circle` it reads the current position to steer back onto the 100 m radius, so it needs the state, not just t.
   - `disturbance.py` looks up which conditions are active at t (held between change points) and converts them to SI.
   - `vehicle.py` solves the physics one step forward, asking `tyre.py` for the tyre forces.
5. After the loop, `sensors.py` turns the list of true states into the 42 ego columns. All bias, gravity leak, noise and 50/25 Hz holding happen here.
6. `writers.py` builds the gt and sim-truth tables from the true states, renames and converts units, and writes the five files.

Only `config.py` reads files and only `writers.py` writes them. Every other module is pure computation, so each can be unit tested on its own.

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
