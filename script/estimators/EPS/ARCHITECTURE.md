# EPS identification architecture (d), M7

```mermaid
flowchart LR
    LOGS["step / sweep / ramp<br/>cleaned ego"] --> INP["inputs.py<br/>read, pick input torque"]
    INP --> FIT["fit.py<br/>column values"]
    FIT <--> COL["column.py<br/>column model"]
    INP --> ACT["actuator.py<br/>bandwidth, rate"]
    FIT --> RUN["run.py"]
    ACT --> RUN
    RUN --> WR["writers.py"] --> OUT["data/eps/"]
```

1. **Read** each log. Choose `T_req` as input if every log has it, else motor torque.
2. **Fit:** try column values until the model's steering angle matches the measured one on all logs at once.
3. **Actuator limits:** bandwidth from the sine sweep; rate limit from the fastest steering speed.
4. **Predict:** run the final model on each log for the predicted-vs-`gt` panel.
5. **Write** the files.

## Files

| File | Job |
| --- | --- |
| `run.py` | Calls the others |
| `inputs.py` | Read logs, pick input torque |
| `column.py` | Single-mass column model with friction |
| `fit.py` | Fit `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d` |
| `actuator.py` | `f_bw`, `δ_rate` |
| `writers.py` | Output files |

## Rules

- **Two entry points, same checks.** CLI reads files; the UI passes the cleaned table and calls `run.identify`.
- **`ego` only.** Never reads `gt` or reference values.
- **Missing log → empty output**, never guessed.

## Requirements

FR-D1 (`column.py`, `fit.py`), FR-D2 (`inputs.py`), FR-D3 (`fit.py`, `actuator.py`), FR-U12 (`writers.py` notice).
