# Nominal identification (a), M1

Finds the nominal vehicle parameters once per vehicle variant, offline, from test-track logs: `Cf0`, `Cr0`, `K_us`, and `Iz` when it is not measured. These become the start values of the online estimators (b), (c) and (e).

## Run

```bash
python -m script.estimators.nominal \
    --measured data/sim/circle/vehicle-measured.csv \
    --circle   <cleaned circle ego csv> \
    --step     <cleaned step-steer ego csv> \
    --sweep    <cleaned sine-sweep ego csv>
```

- `--measured` is required. Every manoeuvre log is optional, but each one unlocks different outputs (see below).
- Log files are `ego` logs already cleaned by the M12 Log Loader: SI units, 100 Hz, short column names (`t`, `delta_sw`, `a_y`, `r`, `v`).

Files are written to `data/nominal/`:

```
nominal-set.csv           Cf0, Cr0, K_us, Iz → start values for (b)(c)(e)
fit-report.csv            residual and uncertainty per estimated parameter, FR-A6 warning
<manoeuvre>-predicted.csv t, r_pred, vy_pred, ay_pred → output error vs gt (scoring)
```

## What each log gives

| Logs given | Outputs |
|---|---|
| Circle only | `K_us` |
| Step-steer and/or sine sweep | `Cf0`, `Cr0`, and `Iz` if not measured |
| All three | All of the above. `K_us` from the circle is cross-checked against `m / L · (lr / Cf0 − lf / Cr0)` |

Week 1 simulator only makes `circle`, so only `K_us` can be checked until step-steer and sine sweep arrive in Week 2.

## Measured parameters file

```
parameter,value,source
m,1600,simulator
lf,1.2,simulator
lr,1.6,simulator
steering_ratio,15.0,simulator
```

- A missing `m`, `lf`, `lr` or `steering_ratio` row stops the run with an error naming it (FR-A5, AC-15).
- An optional `Iz` row makes `Iz` measured: it is held fixed and not estimated.
- Measured values are never estimated or scored.

## Assumptions

- Manoeuvres are driven on a flat track: no bank, no grade.
- Sensor biases are not removed before (a). Each fit has its own constant offset terms instead.
- `gt` logs and reference parameters are not read here. They are only used by scoring.

See `ARCHITECTURE.md` for the module layout and data flow.
