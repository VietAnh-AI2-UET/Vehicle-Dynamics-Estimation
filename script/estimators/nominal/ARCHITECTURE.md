# Nominal Identification Architecture (a), M1

Offline estimator. It reads cleaned `ego` logs of standard manoeuvres plus the measured vehicle parameters, and returns the nominal parameter set with a fit report. It runs once per vehicle variant, not every 10 ms.

## Folder layout

```
script/estimators/nominal/
├── __main__.py      # entry point: python -m script.estimators.nominal --measured … --circle … --step … --sweep …
├── run.py           # wires the modules together; computes nothing itself
├── inputs.py        # the only file reader: cleaned ego csv + measured csv → Python objects; fails on missing columns / rows
├── circle.py        # ISO 4138: picks steady-state samples, fits δ vs a_y → K_us; FR-A6 steering ratio check
├── bicycle.py       # linear bicycle model: δ, v, parameters → predicted r, vy, a_y (used by the fit and by the prediction)
├── transient.py     # ISO 7401 step-steer / sine sweep: fits Cf0, Cr0 (+ Iz when not measured) with offset terms
└── writers.py       # the only file writer: nominal set, fit report, predicted signals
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
2. **Read inputs:** `inputs.py` reads the measured parameters (required) and each manoeuvre log given (optional), and checks the columns `t`, `delta_sw`, `a_y`, `r`, `v`.
3. **Circle (if given):** `circle.py` keeps the steady-state samples, fits `δ = L / R + K_us · a_y` with an offset, and checks `δ_sw / i_s ≈ L / R` (FR-A6, warning only).
4. **Step-steer / sine sweep (if given):** `transient.py` finds the `Cf0`, `Cr0` (and `Iz` if not measured) that make `bicycle.py` reproduce the measured `r` and `a_y`, with constant offset terms for sensor bias.
5. **Predict:** `bicycle.py` runs the final nominal set on each log's `δ` and `v`, giving `r`, `vy`, `a_y` for the output-error panel.
6. **Write outputs:** `writers.py` writes the files into `data/nominal/`.

Only `inputs.py` reads files and only `writers.py` writes them.

## Rules

- **ego only.** (a) never reads `gt` logs or reference parameters (PRD §1.4). Scoring compares (a)'s outputs with them afterwards.
- **Measured stays fixed.** `m`, `lf`, `lr`, `steering_ratio` (and `Iz` if given) are held fixed in every fit and passed through unchanged.
- **Use what is given.** Each manoeuvre log is optional; outputs that need a missing log are left empty, not guessed. Circle alone cannot give `Cf0`, `Cr0`: with `m`, `lf`, `lr` fixed, `K_us` is one equation for two unknowns.
- **Flat track, raw sensors.** No bank or grade is modelled. Biases are not removed upstream, so each fit carries its own offset terms.

## Inputs and outputs

| Input | Content | Required |
|---|---|---|
| Measured parameters | `parameter, value, source`. Rows `m`, `lf`, `lr`, `steering_ratio`; optional `Iz` | Yes (FR-A5) |
| Circle log | Cleaned `ego`, ISO 4138, columns `t`, `delta_sw`, `a_y`, `r`, `v` | No, needed for `K_us` |
| Step-steer log | Cleaned `ego`, ISO 7401, same columns | No, needed for `Cf0`, `Cr0`, `Iz` |
| Sine-sweep log | Cleaned `ego`, ISO 7401, same columns | No, needed for `Cf0`, `Cr0`, `Iz` |

| Output | Content | Used by |
|---|---|---|
| `nominal-set.csv` | `parameter, value`: `Cf0`, `Cr0`, `K_us`, `Iz` | (b)(c)(e) start values, tab (a) table |
| `fit-report.csv` | Residual and uncertainty per estimated parameter (FR-A4), FR-A6 warning | Tab (a) |
| `<manoeuvre>-predicted.csv` | `t, r_pred, vy_pred, ay_pred` | Output error vs `gt` in tab (a) (FR-U9) |

## Requirements covered

| ID | Where |
|---|---|
| FR-A1 | `circle.py` |
| FR-A2 | `transient.py`, `bicycle.py` |
| FR-A3 | `run.py` assembles the nominal set |
| FR-A4 | `circle.py`, `transient.py` return residuals and uncertainty; `writers.py` writes them |
| FR-A5 | `inputs.py` |
| FR-A6 | `circle.py` |
