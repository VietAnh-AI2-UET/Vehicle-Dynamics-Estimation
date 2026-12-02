# Online evaluation architecture

```mermaid
flowchart LR
    SIM["data/sim/*"] --> DATA["data.py<br/>Log Loader: ego, refs, truth"]
    DATA -->|ego only| EXP["experiments.py<br/>run online (a), (d)"]
    DATA -.truth, after the run.-> SC["scoring.py"]
    EXP --> SC
    SC --> WR["writers.py<br/>tables, report, figures"]
```

## The normal drive

Segments in order: `straight`, `lane_keep`, `circle`, `driver_override`, `lane_keep`, `circle` (≈ 290 s, 0–27 m/s). `straight` comes first because it starts at standstill, where the gyro offset is learned. At each segment start the motion state restarts; learned values carry over.

## Faults

Faults go into copies of the inputs, never into the estimator:

- Steering offset: +0.03 rad added to the measured angle (the simulator has none).
- Wrong start steering ratio: `i_s0` +10 %.
- Wrong stiffness prior: `Cf0`, `Cr0` × 0.8 or 1.2, same and opposite.

The twist-correction run uses `k_tbar` from the simulator reference, i.e. it assumes the torsion-bar stiffness is known from a datasheet. It is a fixed column constant, not something the estimator learns.

## Scores

| Score | Meaning |
| --- | --- |
| Final error | Last value minus truth |
| Settle time | Time from which the error stays within ±5 % (for `delta_off`: ±5 % of 0.03 rad) |
| Wobble | Std of the estimate after settling (or over the last 30 % if it never settles) |
| Learned | Scenario alone cut the starting error by more than half |
