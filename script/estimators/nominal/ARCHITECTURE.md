# Nominal identification architecture (a), M1

```mermaid
flowchart LR
    IN["measured params<br/>+ cleaned test logs"] --> INP["inputs.py<br/>read + check"]
    INP --> CI["circle.py<br/>K_us"]
    INP --> TR["transient.py<br/>Cf0, Cr0, Iz"]
    TR <--> BI["bicycle.py<br/>vehicle model"]
    CI --> RUN["run.py<br/>pick final values"]
    TR --> RUN
    RUN --> BI2["bicycle.py<br/>predict motion"]
    BI2 --> WR["writers.py"]
    RUN --> WR
    WR --> OUT["data/nominal/"]
```

1. **Read** the measured file and each given log. Only `t`, steering angle, lateral acceleration, yaw rate and speed are used.
2. **Circle:** keep the steady part of the drive and read off how much extra steering the car needs as cornering grows → `K_us`. Also check the steering ratio (warns only).
3. **Step / sweep:** try tyre-grip values until the vehicle model reproduces the measured yaw rate and lateral acceleration → `Cf0`, `Cr0`, `Iz`. Constant sensor offsets are fitted alongside so they don't distort the result.
4. **Predict:** run the final model on each log for the predicted-vs-`gt` panel.
5. **Write** the files.

## Files

| File | Job |
| --- | --- |
| `run.py` | Calls the others; picks each final value |
| `inputs.py` | Read and check inputs |
| `circle.py` | `K_us` from the circle test |
| `transient.py` | `Cf0`, `Cr0`, `Iz` from step / sweep |
| `bicycle.py` | Simple vehicle model |
| `writers.py` | Output files |

## Rules

- **Two entry points, same checks.** CLI reads files; the UI passes the cleaned table in memory and calls `run.identify`.
- **`ego` only.** Never reads `gt` or reference values.
- **Missing log → empty output**, never guessed.
- **Flat track assumed.** No bank or grade.

## Requirements

FR-A1 (`circle.py`), FR-A2 (`transient.py`, `bicycle.py`), FR-A3 (`run.py`), FR-A4 (fit report), FR-A5 (`inputs.py`), FR-A6 (`circle.py`).
