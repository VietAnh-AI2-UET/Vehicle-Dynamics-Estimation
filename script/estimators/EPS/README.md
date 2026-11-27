# EPS identification (d), M7

Learns how the power-steering column responds, from EPS test logs. Online features (b) and (e) use the result.

**Outputs:**

| Value | Meaning |
| --- | --- |
| `J_c` | Column inertia: how hard it is to spin up |
| `B_c` | Damping: resistance that grows with steering speed |
| `k_tb` | Stiffness: pull back toward centre |
| `T_fric` | Friction: torque needed to start moving |
| `τ_d` | Delay from torque to movement |
| `f_bw` | Bandwidth: fastest wiggle the column can still follow |
| `δ_rate` | Fastest steering speed seen |

## Run

```bash
python -m script.estimators.EPS \
    --step  <cleaned step ego csv> \
    --sweep <cleaned sine-sweep ego csv> \
    --ramp  <cleaned slow-ramp ego csv>
```

- Each log is optional; give at least one. Logs must be cleaned by the Log Loader.
- Output goes to `data/eps/`.

## Which test gives what

| Test | Best for |
| --- | --- |
| Any | All column values, `δ_rate` |
| Step | Delay and inertia |
| Slow ramp | Friction and stiffness |
| Sine sweep | Bandwidth (only this one) |

## Where each value is computed

| Value | File | Function |
| --- | --- | --- |
| `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d` | `fit.py` | `fit_column` |
| `f_bw` | `actuator.py` | `bandwidth` |
| `δ_rate` | `actuator.py` | `rate_limit` |
| Assist map, aligning torque | not implemented (P1) | — |

## Notes

- **Input torque:** uses the controller request `T_req` if every log has it, otherwise motor torque. Current robot-driven data has no `T_req`, so the delay covers motor torque → angle only, not the controller's own delay (FR-U12).
- **`δ_rate`** is the fastest speed seen. It equals the real limit only if a test pushed the EPS to its limit.

## Test

```bash
pytest tests/test_eps.py
```

A synthetic column with known values; the fit must recover each within 10%.
