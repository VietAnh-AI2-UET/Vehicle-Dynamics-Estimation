# Nominal Identification Architecture (a), M1

Offline estimator. It reads cleaned `ego` logs of standard manoeuvres plus the measured vehicle parameters, and returns the nominal parameter set with a fit report. It runs once per vehicle variant, not every 10 ms.

The module reads only 5 columns from each cleaned `ego` log: `t`, `delta_sw`, `a_y`, `r`, `v`

## Folder layout

```
script/estimators/nominal/
├── __main__.py      # entry point: python -m script.estimators.nominal --measured … --circle … --step … --sweep …
├── run.py           # the manager file, it coordinate other submodules
├── inputs.py        # the information reader: cleaned ego csv (or M12 table, from_table) + measured csv → Python objects
├── circle.py        # ISO 4138: picks steady-state samples, fits δ vs a_y → K_us
├── bicycle.py       # linear bicycle model: δ, v, parameters → predicted r, vy, a_y
├── transient.py     # ISO 7401 step-steer / sine sweep: fits Cf0, Cr0 (+ Iz when not measured) with offset terms
└── writers.py       # file writer: nominal set, fit report, predicted signals
```

## Data flow

```mermaid
flowchart LR
    CLI["python -m script.estimators.nominal"] --> MAIN["__main__.py<br/>read command line"]
    MAIN --> RUN["run.py<br/>passes data"]

    subgraph IN["Inputs"]
        MP["vehicle-measured.csv<br/>m, lf, lr, steering_ratio, (Iz)"]
        C["circle ego<br/>(cleaned by M12)"]
        S["step-steer ego<br/>(cleaned by M12)"]
        W["sine-sweep ego<br/>(cleaned by M12)"]
    end
    MP --> INP
    C --> INP
    S --> INP
    W --> INP
    RUN --> INP["inputs.py<br/>files → Python objects"]
    INP -->|measured params, logs| RUN

    RUN -->|circle log + measured| CI["circle.py<br/>K_us"]
    RUN -->|step / sweep logs + measured| TR["transient.py<br/>Cf0, Cr0, (Iz)"]
    TR <--> BI["bicycle.py<br/>linear model"]
    CI -->|K_us, fit line, FR-A6 warning| RUN
    TR -->|Cf0, Cr0, Iz, residuals| RUN
    RUN -->|nominal set| BI
    BI -->|predicted r, vy, a_y| RUN
    RUN --> WR["writers.py"]

    subgraph OUT["data/nominal/"]
        O1["nominal-set.csv"]
        O2["fit-report.csv"]
        O3["&lt;manoeuvre&gt;-predicted.csv"]
    end
    WR --> O1
    WR --> O2
    WR --> O3
```

1. **Start:** `__main__.py` reads the command line and calls `run.py`.
2. **Read inputs:** `inputs.py` reads the measured parameters and each manoeuvre log given, and checks the columns `t`, `delta_sw`, `a_y`, `r`, `v`.
3. **Circle (if given):** `circle.py` keeps the steady-state samples, fits `δ = L / R + K_us · a_y` with an offset, and checks `δ_sw / i_s ≈ L / R`.
4. **Step-steer / sine sweep (if given):** `transient.py` finds the `Cf0`, `Cr0` (and `Iz` if not measured) that make `bicycle.py` reproduce the measured `r` and `a_y`, with constant offset terms for sensor bias.
5. **Predict:** `bicycle.py` runs the final nominal set on each log's `δ` and `v`, giving `r`, `vy`, `a_y` for the output-error panel.
6. **Write outputs:** `writers.py` writes the files into `data/nominal/`.

## Rules

- **Two ways in, same checks.** CLI: `run.run` reads csv files (`load_log`). UI: `script/app` passes the M12 table in memory (`from_table`) and calls `run.identify`. Both keep only `REQUIRED_COLUMNS`.
- **ego only.** (a) never reads `gt` logs or reference parameters (PRD §1.4). Scoring compares (a)'s outputs with them afterwards.
- **Use what is given.** Each manoeuvre log is optional; outputs that need a missing log are left empty, not guessed. Circle alone cannot give `Cf0`, `Cr0`: with `m`, `lf`, `lr` fixed, `K_us` is one equation for two unknowns.
- **Flat track, raw sensors.** No bank or grade is modelled. Biases are not removed upstream, so each fit carries its own offset terms.

## Requirements covered

| ID | Where |
|---|---|
| FR-A1 | `circle.py` |
| FR-A2 | `transient.py`, `bicycle.py` |
| FR-A3 | `run.py` assembles the nominal set |
| FR-A4 | `circle.py`, `transient.py` return residuals and uncertainty; `writers.py` writes them |
| FR-A5 | `inputs.py` |
| FR-A6 | `circle.py` |
