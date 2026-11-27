# UI architecture (M11)

The app is thin: it moves data and draws it. All estimation lives in the estimators and `vde/`; all cleaning in the Log Loader.

## Offline tabs (a), (d)

```mermaid
flowchart LR
    UP["Upload"] --> LD["uploads.py<br/>→ Log Loader"]
    LD -->|ego| EST["estimator<br/>run.identify"]
    EST --> FIG["figures.py / tables.py"]
    LD -->|gt| FIG
    FIG --> PAGE["Tab panel"]
```

1. User uploads files and presses Run.
2. Each ego/gt pair goes through the Log Loader.
3. The estimator gets `ego` only and runs in memory. Nothing is written to disk.
4. Results and `gt` become plots and table rows.
5. Any error (missing column, missing row) shows as one red line.

## Online tabs (b), (c), (e)

One shared sidebar (O) for all three.

1. Combine the measured file with the nominal set (upload, or last Run (a)).
2. Feed the ego log, frame by frame, to the selected backend in `vde/`.
3. For (c), run the packaged slow-parameter code in a separate process.
4. Load `gt` / truth afterwards, only for references.
5. Draw plots and tables.

The (e) closed-loop view just plots the simulator's closed-loop file. It is independent of Run online.

## Files

| File | Job |
| --- | --- |
| `__main__.py` | Start the app |
| `layout.py` | Page: tabs, sidebars, panels |
| `callbacks.py` | Run buttons → (a), (d), closed loop |
| `online.py` | Run online → (b), (c), (e) |
| `simulator_run.py` | Run simulator → every scenario into `data/sim/` |
| `*_view.py`, `*_online.py` | Per-backend plots and runners |
| `slow_upload*.py`, `slow_output_fit.py` | (c) slow-parameter runner |
| `uploads.py` | Upload → temp file → Log Loader |
| `figures.py`, `tables.py` | Plots and rows (pure functions) |

## Rules

- **No estimation logic in the app.**
- **Estimators get `ego` only.** `gt` goes to plots (FR-U8).
- **Keep figures and tables pure**, so tests can call them directly.

## Requirements

FR-U1, U2 (`layout.py`, `uploads.py`) · FR-U4 (start-values line) · FR-U5 (sidebar thresholds) · FR-U8 (`uploads.py`, `callbacks.py`) · FR-U9 (`figures.output_error`) · FR-U10 (ECU overlay) · FR-U11 (state notice) · FR-U12 (EPS notice).
