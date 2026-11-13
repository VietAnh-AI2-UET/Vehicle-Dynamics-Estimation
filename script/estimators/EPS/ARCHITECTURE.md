# EPS identification architecture (d), M7

Offline. Reads cleaned `ego` EPS logs and writes the EPS parameters. Runs once per vehicle variant.

## Folder layout

```
script/estimators/EPS/
├── __main__.py   # CLI: python -m script.estimators.EPS --step … --sweep … --ramp …
├── run.py        # manager: calls the modules below, computes nothing
├── inputs.py     # cleaned ego csv (or M12 table, from_table) → EpsLog; picks T_req or T_EPS
├── column.py     # 1-mass column model: input torque → δ_sw
├── fit.py        # least squares: J_c, B_c, k_tb, T_fric, τ_d
├── actuator.py   # read from the logs: f_bw, δ_rate
└── writers.py    # eps-parameters.csv, fit-report.csv, <name>-predicted.csv
```

## Data flow

```mermaid
flowchart LR
    LOGS["step / sweep / ramp<br/>cleaned ego csv"] --> INP["inputs.py"]
    INP -->|EpsLog ×1–3, input signal| RUN["run.py"]
    RUN --> FIT["fit.py"]
    FIT <--> COL["column.py"]
    FIT -->|J_c, B_c, k_tb, T_fric, τ_d| RUN
    RUN --> ACT["actuator.py"]
    ACT -->|f_bw, δ_rate| RUN
    RUN -->|params| COL
    COL -->|predicted δ_sw| RUN
    RUN --> WR["writers.py"] --> OUT["data/eps/"]
```

1. `inputs.py` reads each log given. `T_req` in all logs → input is `T_req`, else `T_EPS`.
2. `fit.py` finds the column parameters that make `column.py` reproduce `δ_sw` on all logs together.
3. `actuator.py` reads `f_bw` from the sweep and `δ_rate` from all logs.
4. `column.py` runs the final parameters on each log for the output-error panel.
5. `writers.py` writes the files.

## Model

```
J_c · δ̈ = T_in(t − τ_d) + T_sens − B_c · δ̇ − k_tb · δ − T_fric · sign(δ̇)
```

- `T_in` = `T_req` or `T_EPS`.
- `k_tb · δ` stands in for the torsion bar until a 2-mass model is needed.

## Rules

- **Two ways in, same checks.** CLI: `run.run` reads csv files (`load_log`). UI: `script/app` passes the M12 table in memory (`from_table`) and calls `run.identify`.
- **ego only.** Never reads `gt` or reference parameters.
- **Use what is given.** A missing log leaves its outputs empty, never guessed.
- **One `τ_d`.** It comes from the column fit only.

## Requirements covered

| ID | Where |
|---|---|
| FR-D1 | `column.py`, `fit.py` |
| FR-D2 | `inputs.py` (input pick), `fit.py` |
| FR-D3 | `fit.py` (`τ_d`), `actuator.py` (`f_bw`, `δ_rate`), `writers.py` (`τ_d` note) |
| FR-U12 | `writers.py` writes the no-`T_req` note |
