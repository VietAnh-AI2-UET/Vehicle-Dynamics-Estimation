# Architecture

## The big picture

```mermaid
flowchart LR
    SIM["M10 Simulator"] --> EGO["ego log<br/>(car sensors)"]
    SIM --> GT["gt log<br/>(reference instruments)"]
    VEH["Test vehicle"] --> EGO
    VEH --> GT

    EGO --> LOAD["M12 Log Loader"]
    GT --> LOAD

    LOAD -->|ego| OFF["Offline, once per car<br/>(a) Nominal, (d) EPS"]
    LOAD -->|ego| ON["Online, every 10 ms<br/>(b) State, (c) Slow, (e) Driver"]
    OFF -->|start values| ON
    LOAD -->|references| SCORE["Scoring"]
    OFF --> SCORE
    ON --> SCORE
    SCORE --> UI["M11 UI"]
```

One rule holds everything together: **estimators read only the `ego` log.** The `gt` log is for scoring, never an input.

## Where things live

| Path | What |
| --- | --- |
| `docs/VDE-PRD-ENG.md` | Requirements (PRD). History in `docs/VDE-PRD-changelog.md` |
| `docs/signal-mapping.md` | Every signal: name, unit, rate, and how references are made |
| `docs/roadmap.md` | 4-week plan and who owns what |
| `data/motion-signal-list.csv` | The test vehicle's signal list (source of truth) |
| `script/sim/` | M10 simulator |
| `script/log_loader/` | M12 Log Loader |
| `script/estimators/nominal/` | (a) nominal identification, M1 |
| `script/estimators/EPS/` | (d) EPS identification, M7 |
| `script/estimators/online/` | (a), (d) learned online from normal driving (openpilot `paramsd` / `torqued` style) |
| `script/app/` | M11 web UI (Dash); tabs (a), (d) run the online estimators |
| `vde/` | Online estimators (b), (c), (e) — Member B |
| `script/slow_runtime/` | Packaged slow-parameter research code the UI runs for (c) |
| `benchmarks/` | Validation scripts for the online estimators |
| `tests/` | pytest suite |
| `presentation/` | Slides |

Each folder under `script/` has its own `README.md` (how to run) and `ARCHITECTURE.md` (how it works).

## Modules

IDs come from PRD section 4.2. Roadmap milestones are also called M0–M4; they are unrelated.

| Module | Job | Feature | Where |
| --- | --- | --- | --- |
| M1 Offline Identifier | Find base tyre grip and handling | (a) | `script/estimators/nominal/` |
| M2 Bias Removal | Find starting sensor errors | step 0 | `vde/` |
| M3 State Estimator | Sideways slide, road tilt, sensor errors | (b) | `vde/` |
| M4 Observer Blend | Mix estimators by driving situation | (b) | Planned |
| M5 Excitation Gate | Decide if data is rich enough to learn from | (c) | `vde/` |
| M6 Slow Param Adapter | Update tyre grip while driving | (c) | `vde/`, `script/slow_runtime/` |
| M7 EPS Model | Steering column model | (d) | `script/estimators/EPS/` |
| M8 Driver Model | Simulated driver (simulation only) | (e) | `script/sim/driver.py` |
| M9 Driver Torque Estimator | Driver torque, hands-on flag | (e) | `vde/driver_torque.py` |
| M10 Simulator | Generate test logs | all | `script/sim/` |
| M11 UI | Load files, run, show results | all | `script/app/` |
| M12 Log Loader | Clean and align logs | all | `script/log_loader/` |
