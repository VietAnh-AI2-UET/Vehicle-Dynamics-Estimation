# Simulator (M10)

Generates synthetic test-vehicle logs for the Vehicle Dynamics Estimation prototype.

## Run

```bash
python -m script.sim script/sim/configs/<scenario>.yaml
```

Scenarios in `configs/`:

| Config | Test |
|---|---|
| `straight.yaml` | Straight line |
| `circle.yaml` | ISO 4138 constant radius |
| `step_steer.yaml` | ISO 7401 step-steer |
| `sine_sweep.yaml` | ISO 7401 sine sweep |
| `slow_ramp.yaml` | EPS slow ramp (tab (d)) |

Files are written to `data/sim/<scenario>/`, e.g. `data/sim/circle/`:

```
<scenario>-ego.csv        what the ECU sees (estimators read only this)
<scenario>-gt.csv         reference instrument signals
<scenario>-sim-truth.csv  answers for scoring (simulator only)
vehicle-measured.csv      m, lf, lr, steering_ratio → tab (a) input
vehicle-reference.csv     Cf0, Cr0, Iz, K_us → tab (a) scoring
                          J_c, B_c, k_tb, T_fric, tau_d → tab (d) scoring
```

Same config and seed always give identical files.

## Driving inputs (ISO 7401)

`step_steer` and `sine_sweep` are open loop: the steering wheel command $\delta_{sw}(t)$ depends on time only, at constant speed $v$. Both size their amplitude $A$ so that the linear bicycle model reaches `ay_target` in steady state:

```math
A = i_s \, \frac{a_{y,\mathrm{target}} \, (L + K_{us} v^2)}{v^2},
\qquad L = l_f + l_r,
\qquad K_{us} = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right)
```

**Step-steer.** Ramp at rate $\dot\delta$ (`rate_degs`) from $t_0$ (`t_start`), hold for $T_h$ (`hold_s`), ramp back to 0:

```math
\delta_{sw}(t) =
\begin{cases}
A \, \mathrm{clip}\!\left(\dfrac{t - t_0}{T_r}, 0, 1\right) & t < t_1 \\[1ex]
A \, \mathrm{clip}\!\left(1 - \dfrac{t - t_1}{T_r}, 0, 1\right) & t \ge t_1
\end{cases}
\qquad T_r = \frac{A}{\dot\delta},
\quad t_1 = t_0 + T_r + T_h
```

**Sine sweep.** Linear chirp from $f_0$ (`f_start_hz`) at $t_0$ to $f_1$ (`f_end_hz`) at $t_0 + T$, with $T$ = `duration_s` $- t_0$ and $\tau = t - t_0$. The amplitude fades in over the first cycle:

```math
\delta_{sw}(t) = \min(f_0 \tau, 1) \, A \sin\!\left(2\pi\left(f_0 \tau + \frac{f_1 - f_0}{2T} \tau^2\right)\right),
\qquad \tau > 0
```

The steering robot adds a first-order lag ($\tau_s$ = 0.05 s) between $\delta_{sw}$ and the logged angle, and the Pacejka tyre gives slightly less $a_y$ than the linear model (about 3 % at 4 m/s²).

## Slow ramp (EPS)

Not an ISO 7401 test. A slow triangle so inertia and damping hardly matter, and the torque mostly shows $k_{tb}$ and $T_{fric}$. Amplitude $A$ (`amplitude_deg`), rate $\dot\delta$ (`rate_degs`), $s = \dot\delta\,(t - t_0) \bmod 4A$:

```math
\delta_{sw}(t) =
\begin{cases}
s & s < A \\
2A - s & A \le s < 3A \\
s - 4A & s \ge 3A
\end{cases}
```

## EPS torques (hands off)

Every scenario. The driver does not touch the wheel, so `Steering torque` = 0. The motor makes all the torque the column needs to follow the true angle $\delta$, sent $\tau_d$ early:

```math
T_{EPS}(t) = J_c\,\ddot\delta + B_c\,\dot\delta + k_{tb}\,\delta + T_{fric}\,\mathrm{sign}(\dot\delta) \quad \text{evaluated at } t + \tau_d
```

This is the tab (d) column model solved for torque, so tab (d) sees data from exactly its own model. Not modelled yet (Week 3): tyre self-aligning torque, driver hands, motor bandwidth and rate limits.

## Make a new scenario
You need 3 file:
- `script/sim/configs/<scenario>.YAML`
- `script/sim/configs/<scenario>-disturbance.csv`
- `script/sim/configs/vehicle-true.csv`

See `ARCHITECTURE.md` for the module layout and data flow.
