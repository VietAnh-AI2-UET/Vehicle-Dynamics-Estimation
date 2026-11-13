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

All five are fitted together by `fit_column` in `fit.py`, using the 1-mass column in `column.py`:

```
J_c · δ̈ = T_in(t − τ_d) + T_sens − B_c · δ̇ − k_tb · δ − T_fric · sign(δ̇)
```

`T_in` is `T_req` when every log has it, otherwise `T_EPS`.

1. `simulate` runs the model on each log's own input torque. It starts from the first measured angle and speed and steps with semi-implicit Euler. When the column is nearly still (`|δ̇| < 1e-3 rad/s`) and the other torques add up to no more than `T_fric`, friction holds it stuck. Friction can stop the column within a step but never push it backwards.
2. `_residuals` stacks predicted minus measured `δ_sw` for every log, end to end.
3. `scipy.optimize.least_squares` finds the 5 values that minimise this stack. It starts from typical car-column values `[0.05, 0.5, 2.0, 1.0, 0.02]` and stays within bounds.
4. Each std comes from the Jacobian, `cov = s² · (JᵀJ)⁻¹`. The angle residual RMS is reported per log.

What each parameter does in the model:

- **`J_c`**: resists angular acceleration. The step log pins it down best.
- **`B_c`**: torque that grows with steering speed `δ̇`.
- **`k_tb`**: torque that grows with angle `δ`. It stands in for the torsion bar until a 2-mass model is needed. The slow ramp pins it down best.
- **`T_fric`**: fixed torque against motion, with stick at low speed. The slow ramp pins it down best.
- **`τ_d`**: delay on the input torque, applied by interpolating `T_in` at `t − τ_d`. With `T_EPS` as input, it covers motor torque → angle only, so controller latency can't be identified (FR-U12).

### `f_bw`: actuator bandwidth

`bandwidth` in `actuator.py`, on the sine-sweep log only (`None` without one):

1. Welch estimates of input PSD `P_uu`, cross-spectrum `P_uy` (input torque → `δ_sw`) and coherence, with `nperseg = min(len, 1024)`.
2. Keep bins with `f > 0` and coherence ≥ 0.8. The others are mostly noise.
3. Gain `= 20 · log10(|P_uy| / P_uu)` dB. The reference is the gain at the lowest kept bin.
4. `f_bw` is the first frequency where the gain falls 3 dB below that reference. It is `None` if the gain never falls that far within the sweep, or if no bin is coherent.

### `δ_rate`: rate limit

`rate_limit` in `actuator.py`: the largest `|δ̇_sw|` (`delta_sw_dot`) in any log. It is the fastest speed seen, so it is only the true limit if some log pushed the EPS to saturation. Otherwise it is a lower bound.

### Assist map, `T_aligning`

Not estimated (FR-D4, FR-D5 are P1).

## Tests

```bash
pytest tests/test_eps.py
```

A 1 ms synthetic column with known parameters. The fit recovers all five within 10 %, plus `f_bw` (AC-08).
