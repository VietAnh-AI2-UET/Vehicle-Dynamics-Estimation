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

Notation: $\delta = \delta_{sw} / i_s$ is the road wheel angle, $L = l_f + l_r$ is the wheelbase, and $m, l_f, l_r, i_s$ are measured.

### `K_us`: understeer gradient

In steady cornering on a circle of radius $R$:

```math
\delta = \frac{L}{R} + K_{us}\, a_y
```

On a circle $L/R$ is constant, so $K_{us}$ is the slope of $\delta$ against $a_y$. A sensor bias $b$ in $a_y$ only shifts the intercept, since $\delta = (L/R - K_{us} b) + K_{us}\, a_y^{\text{meas}}$. Over the steady-state samples $i$ (where $\delta_{sw}$, $v$ and $r$ are nearly constant and $v > 2$ m/s):

```math
(\hat K_{us}, \hat c) = \arg\min_{K_{us},\, c} \sum_i \left( \delta_i - K_{us}\, a_{y,i} - c \right)^2
```

- A right-hand circle ($r < 0$) has both $\delta$ and $a_y$ multiplied by $-1$ first, so $K_{us} > 0$ always means understeer.
- $\sigma_{K_{us}}$ comes from the least-squares covariance.

With no circle log, $K_{us}$ comes from the transient fit below instead:

```math
K_{us} = \frac{m}{L} \left( \frac{l_r}{C_{f0}} - \frac{l_f}{C_{r0}} \right)
```

When both logs are given, the circle value is used and this formula is the cross-check.

### `Cf0`, `Cr0`, `Iz`: transient fit

Linear bicycle model, with lateral velocity $v_y$ and yaw rate $r$ as states:

```math
\begin{aligned}
\alpha_f &= \delta - \frac{v_y + l_f r}{v}, & F_{yf} &= C_f\, \alpha_f \\
\alpha_r &= -\frac{v_y - l_r r}{v}, & F_{yr} &= C_r\, \alpha_r \\
\dot v_y &= \frac{F_{yf} + F_{yr}}{m} - v\, r, & \dot r &= \frac{l_f F_{yf} - l_r F_{yr}}{I_z} \\
a_y &= \frac{F_{yf} + F_{yr}}{m}
\end{aligned}
```

With $\theta = [C_{f0},\ C_{r0},\ b_r,\ b_{ay},\ I_z]$ ($I_z$ left out when measured), let $\hat r_k(\theta)$ and $\hat a_{y,k}(\theta)$ be the model driven by the measured $\delta_{sw}$ and $v$ of every step-steer and sine-sweep log, starting from $v_y = 0$ and the first measured $r$. Then:

```math
\hat\theta = \arg\min_{\theta} \sum_k \left[ \left( \frac{r_k - \hat r_k - b_r}{\sigma_r} \right)^2 + \left( \frac{a_{y,k} - \hat a_{y,k} - b_{ay}}{\sigma_{a_y}} \right)^2 \right]
```

- $\sigma_r$ and $\sigma_{a_y}$ are the spreads of the measured signals, so both count equally.
- $b_r$ and $b_{ay}$ absorb constant sensor biases. They go into the fit report, not the nominal set.
- Uncertainty: $\operatorname{Cov}(\hat\theta) \approx s^2 (J^\top J)^{-1}$, with $J$ the Jacobian of the residuals and $s^2 = \lVert e \rVert^2 / (N - p)$.

What each parameter does: $C_{f0}$ and $C_{r0}$ set the steady-state $r$ and $a_y$ gain and the yaw damping. $I_z$ sets how fast $r$ responds to a steer input.

See `ARCHITECTURE.md` for the module layout and data flow.
