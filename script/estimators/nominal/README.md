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

## Where each parameter is computed
| params | location | main computation function |
|---|---|---|
| `Cf0` (front cornering stiffness) | `transient.py` | `fit_transient` |
| `Cr0` (rear cornering stiffness) | `transient.py` | `fit_transient` |
| `K_us` (understeer gradient) | `circle.py` (fallback: `bicycle.py`) | `fit_circle` (fallback: `understeer_gradient`) |
| `Iz` (yaw inertia) | `transient.py` (only when not in the measured file) | `fit_transient` |

`_build_nominal_set` in `run.py` picks which result each value comes from.

## How each parameter being estimated
### `K_us`: Understeer
`K_us` (rad/(m/s²)) comes from one of two places, picked by `_build_nominal_set` in `run.py`:

**1. From the circle log (preferred): `fit_circle` in `circle.py`**

In steady cornering the bicycle model gives `δ = L / R + K_us · a_y`. On a constant-radius circle `L / R` is fixed, so `K_us` is the slope of `δ` against `a_y`:

1. Keep the steady-state samples only (`_steady_state_mask`): after a 1 s moving average, the rates of `δ_sw`, `v` and `r` must be below their limits, and `v > 2 m/s`. At least 20 samples are needed.
2. Convert to road wheel angle: `δ = δ_sw / steering_ratio`.
3. Mirror a right-hand circle (median `r < 0`) by flipping the sign of `δ` and `a_y`, so `K_us > 0` always means understeer.
4. Fit a least-squares line `δ = K_us · a_y + intercept` (`_fit_line`). The slope is `K_us`, and its std comes from the fit covariance. The intercept holds `L / R` plus any constant `a_y` bias, which is why no bias removal is needed first. The fit needs `a_y` to span at least 0.5 m/s².

**2. From the cornering stiffnesses (fallback): `understeer_gradient` in `bicycle.py`**

With no circle log but a transient fit, `K_us` is derived from `Cf0`, `Cr0` and the measured `m`, `lf`, `lr`:

```
K_us = m / L · (lr / Cf0 − lf / Cr0),   L = lf + lr
```

When both are available, the circle value is used, and the formula value is written next to it in the report as a cross-check (`writers.py`).

### `Cf0`, `Cr0`, `Iz`: transient fit

All three are fitted together by `fit_transient` in `transient.py`, on every step-steer and sine-sweep log at once. `Iz` is only fitted when the measured file has no `Iz` row. Otherwise it is held at the measured value.

The model is the linear bicycle model in `bicycle.py`, with `m`, `lf`, `lr`, `steering_ratio` held at their measured values:

```
α_f = δ − (v_y + lf · r) / v        F_yf = Cf · α_f
α_r = −(v_y − lr · r) / v           F_yr = Cr · α_r
v̇_y = (F_yf + F_yr) / m − v · r
ṙ   = (lf · F_yf − lr · F_yr) / Iz
a_y = (F_yf + F_yr) / m
```

`δ = δ_sw / steering_ratio`, and `v` is clamped to at least 1 m/s.

1. `simulate` runs the model on each log's measured `δ_sw` and `v` with RK4. It starts from `v_y = 0` and the first measured `r`.
2. `_residuals` stacks `measured − (predicted + offset)` for `r` and `a_y` over all logs. Each signal is divided by its own std, so `r` and `a_y` weigh the same. Two constant offsets, `b_r` and `b_ay`, are fitted with the parameters to absorb sensor bias. They go into `fit-report.csv` but not into the nominal set.
3. `scipy.optimize.least_squares` (`trf`) finds `[Cf0, Cr0, b_r, b_ay]` (`+ Iz`). It starts from `Cf0 = Cr0 = 50 · m`, offsets `0`, `Iz = m · lf · lr`. The lower bound is 1 for the stiffnesses and `Iz`. If the fit does not converge, the run stops with an error.
4. Each std comes from the Jacobian, `cov = s² · (JᵀJ)⁻¹`. The residual RMS is reported for `r` and `a_y`, in their own units.

What each parameter does in the model:

- **`Cf0`**: front axle lateral force per rad of front slip angle, in N/rad.
- **`Cr0`**: the same for the rear axle. Together with `Cf0`, it sets the steady-state `r` and `a_y` gain and the yaw damping.
- **`Iz`**: resists yaw acceleration, so it mostly sets how fast `r` responds to a steer input. The step-steer and sine sweep pin it down.

See `ARCHITECTURE.md` for the module layout and data flow.
