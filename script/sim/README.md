# Simulator (M10)

Makes fake test drives. We choose the car, the road and the faults; the simulator works out how the car moves and writes the logs a real test vehicle would produce, plus an answer key for scoring.

## Run

```bash
python -m script.sim script/sim/configs/<scenario>.yaml
```

| Option | Does |
| --- | --- |
| `--out <dir>` | Output root (default `data/sim`) |
| `--slow-inputs` | Also write road-tilt and starting nominal files for tab (c) |

## Scenarios

| Config | Test | Used by |
| --- | --- | --- |
| `straight.yaml` | Straight line | (b) |
| `circle.yaml` | ISO 4138 constant circle | (a) |
| `step_steer.yaml` | ISO 7401 sudden steer | (a), (b), (d) |
| `sine_sweep.yaml` | ISO 7401 wavy steer, slow to fast | (a), (d) |
| `slow_ramp.yaml` | Slow steering back and forth | (d) |
| `lane_keep.yaml` | Driver + EPS keep a lane (closed loop) | (e) |
| `driver_override.yaml` | Lane keep; driver pulls 1.6 m left (10–13 s), then right (21–24 s) | (e) override |
| `online-demo/cf-drop-1676106/` | Wavy steer; front grip drops 10 % at 17.85 s | (b), (c) |
| `online-demo/cr-drop-1676107/` | Wavy steer; rear grip drops 10 % at 17.85 s | (b), (c) |
| `online-demo/ac06-iz-short-1666206/` | Wavy steer; front grip drops 10 % at 20.16 s | (b), (c) |
| `online-demo/straight-1676505/` | Straight line, no grip change (control case) | (b), (c) |

11 scenarios in total. The app's simulator tab runs all of them with `--slow-inputs` on.

## Output (`data/sim/<scenario>/`)

One folder per scenario, named after the config file. `online-demo` cases are not nested: `online-demo/cf-drop-1676106/` writes to `data/sim/cf-drop-1676106/`.

| File | What | Who reads it |
| --- | --- | --- |
| `<scenario>-ego.csv` | Car sensors, with noise and offsets | Estimators (the only file they read) |
| `<scenario>-gt.csv` | Reference instruments, clean | Scoring |
| `<scenario>-sim-truth.csv` | The answer key | Scoring (simulator only) |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` | Tab (a) input |
| `vehicle-reference.csv` | True values of what (a) and (d) estimate | Scoring |
| `<scenario>-closed-loop.csv` | Driver torque, motor torque, lane offset | Tab (e), `lane_keep` and `driver_override` only |
| `vehicle-handwheel.csv` | Steering-wheel calibration | (e), `lane_keep` and `driver_override` only |
| `vehicle-nominal.csv`, `road-tilt-observations.csv` | Start values, road tilt | (c), with `--slow-inputs` |

Files per scenario (with `--slow-inputs`):

| Scenario folder | Files |
| --- | --- |
| `straight`, `circle`, `step_steer`, `sine_sweep`, `slow_ramp` | 7: ego, gt, sim-truth, measured, reference, nominal, road-tilt |
| `lane_keep`, `driver_override` | 9: the 7 above + closed-loop, handwheel |
| `cf-drop-1676106`, `cr-drop-1676107`, `ac06-iz-short-1666206`, `straight-1676505` | 7: same as the first row |

Same config + same seed → identical files.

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

In open-loop scenarios, the driver does not touch the wheel, so `Steering torque` = 0. The motor makes all the torque the column needs to follow the true angle $\delta$, sent $\tau_d$ early:

```math
T_{EPS}(t) = J_c\,\ddot\delta + B_c\,\dot\delta + k_{tb}\,\delta + T_{fric}\,\mathrm{sign}(\dot\delta) \quad \text{evaluated at } t + \tau_d
```

This is the tab (d) column model solved for torque, so tab (d) sees data from exactly its own model. The `lane_keep` scenario uses the two-mass column with driver torque and tyre aligning torque.

## Make a new scenario

Add to `script/sim/configs/`:

- `<scenario>.yaml` — how the car is driven
- `<scenario>-disturbance.csv` — faults over time

`vehicle-true.csv` (the car) is shared. Formats: [FILE-FORMATS.md](FILE-FORMATS.md).

## Test

```bash
pytest tests/test_sim.py
```
