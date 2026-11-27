# Log Loader architecture (M12)

```mermaid
flowchart LR
    IN["raw ego / gt / truth"] --> RD["reader.py<br/>read CSV"]
    RD --> CV["convert.py<br/>rename, SI units"]
    CV --> RS["resample.py<br/>one 100 Hz clock"]
    RS --> CK["check required columns"]
    RS --> RF["refs.py<br/>build references"]
    CK --> WR["writers.py"]
    RF --> WR
    WR --> OUT["data/clean/"]
```

1. **Read** each file as given.
2. **Convert:** keep known signals, rename them, convert to SI.
3. **Resample:** put `ego` and `gt` on one 10 ms grid where both have data.
4. **Check** that the requested feature's columns exist (only with `--for`).
5. **References:** build `_ref` columns from `gt`; truth replaces any it has.
6. **Write** the files.

## Files

| File | Job |
| --- | --- |
| `run.py` | Calls the others in order |
| `signals.py` | The signal table (copy of signal-mapping section 2) |
| `reader.py` | Read CSV; check required columns |
| `convert.py` | Rename, convert units |
| `resample.py` | 100 Hz grid |
| `refs.py` | Reference columns and tiers |
| `writers.py` | Write `data/clean/` |

## Resampling

- Most signals: straight-line between samples.
- Flags, states, counters: hold the last value.
- Gaps over 0.2 s: left empty, never filled.

## Requirements

FR-A5 / AC-15 (`reader.py`), FR-U8 (`run.py`: estimators get `ego` only), AC-16 (`convert.py`, `resample.py`), AC-17 (`refs.py`).
