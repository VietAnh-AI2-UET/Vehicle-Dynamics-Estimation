# Log Loader architecture, M12

Runs first, once per uploaded log. Every estimator and scoring reads its output.

## Folder layout

```
script/log_loader/
├── __main__.py   # CLI: python -m script.log_loader --ego … --gt … --truth … --for …
├── run.py        # manager: calls the modules below, computes nothing
├── signals.py    # the signal table (data only): CSV name → code name, unit, rate
├── reader.py     # raw csv → table; required-column check
├── convert.py    # rename to code names, convert to SI
├── resample.py   # 100 Hz grid, join ego and gt on t
├── refs.py       # _ref columns from gt, override with simulator truth
└── writers.py    # data/clean/*.csv
```

## Data flow

```mermaid
flowchart LR
    E["raw ego csv"] --> RD["reader.py"]
    G["raw gt csv<br/>(optional)"] --> RD
    T["sim truth csv<br/>(optional)"] --> RD
    RD --> CV["convert.py<br/>rename, SI"]
    CV --> RS["resample.py<br/>100 Hz, join on t"]
    RS -->|ego| CK["reader.check_required"]
    RS -->|ego, gt| RF["refs.py<br/>from gt, then truth"]
    CK --> WR["writers.py"]
    RF --> WR
    WR --> OUT["data/clean/"]
```

1. `reader.py` reads each file as given.
2. `convert.py` keeps known signals, renames them, converts to SI. Truth is already SI and skips this.
3. `resample.py` builds one 10 ms grid over the time ego and gt both cover, and puts every column on it.
4. `reader.check_required` stops the run if a feature's column is missing (only with `--for`).
5. `refs.py` derives the `_ref` columns from gt, then truth replaces any it has.
6. `writers.py` writes the files.

## Resampling

| Signal | Method |
|---|---|
| Default | Linear |
| `flag`, `state`, `count` units | Hold last value |
| `gt_yaw` | Unwrap, then linear |
| Gap > 0.2 s | NaN, never filled |

## Requirements covered

| ID | Where |
|---|---|
| FR-A5, AC-15 | `reader.check_required` |
| FR-U8 | `run.Log`: estimators get `ego` only |
| AC-16 | `convert.py`, `resample.py` |
| AC-17 | `refs.py`: tiers, truth override |
