# EPS identification (d), M7

Fits a steering column model offline from EPS test logs. Outputs `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate`. (b)(e) use them as the EPS model.

## Run

```bash
python -m script.estimators.EPS \
    --step  <cleaned step ego csv> \
    --sweep <cleaned sine-sweep ego csv> \
    --ramp  <cleaned slow-ramp ego csv>
```

- Each log is optional. At least one is required.
- Logs are `ego` logs cleaned by M12. Columns in [FILE-FORMATS.md](FILE-FORMATS.md).
- Outputs go to `data/eps/`.

## What each log gives

| Log | Gives |
|---|---|
| Any | `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d` (column fit), `δ_rate` |
| Sine sweep | `f_bw` |

Step and slow ramp make the fit better: step for `τ_d` and `J_c`, slow ramp for `T_fric` and `k_tb`.

## Where each parameter is computed

| params | location | main computation function |
|---|---|---|
| `J_c` (column inertia) | `fit.py` | `fit_column` |
| `B_c` (column damping) | `fit.py` | `fit_column` |
| `T_fric` (Coulomb friction) | `fit.py` | `fit_column` |
| `k_tb` (torsion bar stiffness) | `fit.py` | `fit_column` |
| Assist map | not implemented | — (FR-D4, P1) |
| `T_aligning` (tyre aligning torque) | not implemented | — (FR-D5, P1) |
| `τ_d` (actuator latency) | `fit.py` | `fit_column` |
| `f_bw` (actuator bandwidth) | `actuator.py` | `bandwidth` |
| `δ_rate` (rate limit) | `actuator.py` | `rate_limit` |

`fit_column` fits all five column parameters together, by least squares on the angle that `column.simulate` predicts.

## How each parameter being estimated

### `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`: column fit

1-mass steering column, driven by the input torque $T_{in}$ ($T_{req}$ when every log has it, otherwise $T_{EPS}$) and the torsion bar torque $T_{sens}$:

```math
J_c\, \ddot\delta = T_{in}(t - \tau_d) + T_{sens} - B_c\, \dot\delta - k_{tb}\, \delta + T_f
```

Coulomb friction with stick, where $T_{net}$ is the sum of the other torques:

```math
T_f =
\begin{cases}
-T_{fric}\, \operatorname{sign}(\dot\delta) & |\dot\delta| > \varepsilon \quad \text{(sliding)} \\
-T_{net} & |\dot\delta| \le \varepsilon,\ |T_{net}| \le T_{fric} \quad \text{(stuck)} \\
-T_{fric}\, \operatorname{sign}(T_{net}) & \text{otherwise (breaking away)}
\end{cases}
```

With $\theta = [J_c,\ B_c,\ k_{tb},\ T_{fric},\ \tau_d]$, let $\hat\delta_k(\theta)$ be the model angle on each log's own input, starting from the first measured angle and speed. All logs are fitted together, within physical bounds:

```math
\hat\theta = \arg\min_{\theta} \sum_k \left( \hat\delta_k(\theta) - \delta_k \right)^2,
\qquad
\operatorname{Cov}(\hat\theta) \approx s^2 (J^\top J)^{-1}
```

What each parameter does:

- $J_c$ resists angular acceleration. The step log pins it down best.
- $B_c$ gives torque proportional to $\dot\delta$.
- $k_{tb}$ gives torque proportional to $\delta$. It stands in for the torsion bar until a 2-mass model is needed. The slow ramp pins it down best.
- $T_{fric}$ is a fixed torque against motion. The slow ramp pins it down best.
- $\tau_d$ delays the input. With $T_{EPS}$ as input, it covers motor torque → angle only, so controller latency can't be identified (FR-U12).

### `f_bw`: actuator bandwidth

From the sine-sweep log, with input $u = T_{in}$ and output $y = \delta_{sw}$:

```math
H(f) = \frac{S_{uy}(f)}{S_{uu}(f)}, \qquad G(f) = 20 \log_{10} |H(f)| \ \text{dB}
```

$S_{uu}$ and $S_{uy}$ are Welch auto- and cross-spectra. Only frequencies with coherence $\gamma^2(f) \ge 0.8$ are kept. With $f_0$ the lowest kept frequency:

```math
f_{bw} = \min \{\, f : G(f) < G(f_0) - 3\ \text{dB} \,\}
```

$f_{bw}$ is empty when there is no sweep, or when the gain never drops 3 dB within it.

### `δ_rate`: rate limit

```math
\delta_{rate} = \max_{\text{all logs},\, k} |\dot\delta_{sw,k}|
```

This is the fastest steering speed seen, so it equals the true limit only if some log drove the EPS to saturation. Otherwise it is a lower bound.

### Assist map, `T_aligning`

Not estimated (FR-D4, FR-D5 are P1).

## Tests

```bash
pytest tests/test_eps.py
```

A 1 ms synthetic column with known parameters. The fit recovers all five within 10 %, plus `f_bw` (AC-08).
