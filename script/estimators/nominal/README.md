# Nominal identification (a), M1

Finds a car model's base tyre grip and handling from standard track tests, once per model. The results become start values for the online features (b), (c), (e).

**Outputs:** `Cf0`, `Cr0` (front/rear tyre grip), `K_us` (how much the car understeers), and `Iz` (how hard the car is to spin) if not measured.

## Run

```bash
python -m script.estimators.nominal \
    --measured data/sim/circle/vehicle-measured.csv \
    --circle   <cleaned circle ego csv> \
    --step     <cleaned step-steer ego csv> \
    --sweep    <cleaned sine-sweep ego csv>
```

- `--measured` is required. Each test log is optional.
- Logs must be cleaned by the Log Loader first.
- Output goes to `data/nominal/`.

## Which test gives what

| Test | Gives |
| --- | --- |
| Circle (ISO 4138): drive a fixed circle, speed up slowly | `K_us` |
| Step-steer / sine sweep (ISO 7401): sudden or wavy steering | `Cf0`, `Cr0`, `Iz` |
| All three | Everything; circle `K_us` cross-checks the others |

The circle alone can't give `Cf0` and `Cr0`: one test result, two unknowns.

## Measured parameters file

```
parameter,value,source
m,1600,simulator
lf,1.2,simulator
lr,1.6,simulator
steering_ratio,15.0,simulator
```

- A missing row stops the run with an error naming it (FR-A5, AC-15).
- Add an `Iz` row to fix `Iz` instead of estimating it.
- Measured values are never estimated or scored.

## Where each value is computed

| Value | File | Function |
| --- | --- | --- |
| `K_us` | `circle.py` (fallback: `bicycle.py`) | `fit_circle` (fallback: `understeer_gradient`) |
| `Cf0`, `Cr0`, `Iz` | `transient.py` | `fit_transient` |

## Output files

| File | Content |
| --- | --- |
| `nominal-set.csv` | `Cf0`, `Cr0`, `K_us`, `Iz` → start values |
| `fit-report.csv` | Uncertainty and fit error per value; steering-ratio warning |
| `<test>-predicted.csv` | Model's predicted yaw rate, `vy`, `a_y` → compared with `gt` |

## Test

```bash
pytest tests/test_nominal.py
```
