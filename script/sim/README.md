# Simulator (M10)

Makes fake test drives. You choose the car, the road and the faults; the simulator computes the motion and writes the sensor logs a real car would produce, plus truth files for scoring.

## Run

Run one scenario from the CLI:

```bash
python -m script.sim script/sim/configs/<scenario>.yaml
```

| Option | Does |
| --- | --- |
| `--out <dir>` | Output root (default `data/sim`) |
| `--slow-inputs` | Also write road-tilt and starting nominal files for tab (c) |

In the app, **Run simulator** runs all 7 single scenarios (with `--slow-inputs`) and builds the 2 joined long drives below (9 scenario folders in total).

## Scenarios

### Single scenarios (`script/sim/configs/*.yaml`)

| Config | Test | Used by |
| --- | --- | --- |
| `straight.yaml` | Straight line (with standstill) | (a), (b), (c) |
| `circle.yaml` | ISO 4138 constant circle | (a) |
| `step_steer.yaml` | ISO 7401 sudden steer | (a), (b), (d) prior |
| `sine_sweep.yaml` | ISO 7401 wavy steer, slow to fast | (a), (d) prior |
| `slow_ramp.yaml` | Slow steering back and forth | (d) prior |
| `lane_keep.yaml` | Driver + EPS keep a lane (closed loop) | (e) |
| `driver_override.yaml` | Lane keep; driver pulls 1.6 m left (10–13 s), then right (21–24 s) | (e) override |

### Long drives (`script/sim/configs/long_drive*/`)

| Folder | Drive | Used by |
| --- | --- | --- |
| [`long_drive/`](configs/long_drive/README.md) | 1200 s drive: 35 mixed segments (`ld01`–`ld35`: straight, circle, sine sweep, step steer, lane keep at 40/60/80 km/h) | online (a), (d) |
| [`long_drive_kstep/`](configs/long_drive_kstep/README.md) | Same 1200 s drive, with segments 25–35 (`ldk25`–`ldk35`) at 0.85× tyre grip from 800 s onward | online (a), (d) |

The simulator runs one manoeuvre per config, so each long drive is simulated segment by segment and then stitched into one log by [`join.py`](join.py) (`script.sim.join.join`). Time `t` runs on across joins, and a `Segment` column names each piece. Readers reset motion state at each `Segment` change (since pieces are simulated apart) while keeping learned parameters.

## Output (`data/sim/<scenario>/`)

One folder per scenario, named after the config (or long-drive folder).

| File | What | Who reads it |
| --- | --- | --- |
| `<scenario>-ego.csv` | Car sensors, with noise and offsets | Estimators (the only sensor log they read) |
| `<scenario>-gt.csv` | Reference instruments, clean | Scoring |
| `<scenario>-sim-truth.csv` | Full simulator answer key | Scoring (simulator only) |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` | Tab (a) input |
| `vehicle-reference.csv` | True values of what (a) and (d) estimate (incl. `steering_ratio`, `delta_off`) | Scoring |
| `<scenario>-closed-loop.csv` | Driver torque, motor torque, lane offset | Tab (e), `lane_keep` and `driver_override` only |
| `vehicle-handwheel.csv` | Steering-wheel calibration | Tab (e), `lane_keep` and `driver_override` only |
| `vehicle-nominal.csv`, `road-tilt-observations.csv` | Start values, road tilt | Tab (c), with `--slow-inputs` |

Files per folder (when built via the app or `--slow-inputs`):

| Scenario folder | Files |
| --- | --- |
| `straight`, `circle`, `step_steer`, `sine_sweep`, `slow_ramp` | 7: ego, gt, sim-truth, measured, reference, nominal, road-tilt |
| `lane_keep`, `driver_override` | 9: the 7 above + closed-loop, handwheel |
| `long_drive`, `long_drive_kstep` | 5: joined ego, gt, sim-truth + measured, reference |

Same config + same seed → identical files.

## Driving inputs & EPS torques

**ISO 7401 (`step_steer`, `sine_sweep`).** Open loop at constant speed $v$. Amplitude $A$ is sized from the linear bicycle model to hit `ay_target` in steady state:

```math
A = i_s \, \frac{a_{y,\mathrm{target}} \, (L + K_{us} v^2)}{v^2},
\qquad L = l_f + l_r,
\qquad K_{us} = \frac{m}{L}\left(\frac{l_r}{C_f} - \frac{l_f}{C_r}\right)
```

- **Step-steer:** ramp at $\dot\delta$ (`rate_degs`) from $t_0$ (`t_start`), hold for $T_h$ (`hold_s`), ramp back to 0.
- **Sine sweep:** linear chirp from $f_0$ (`f_start_hz`) to $f_1$ (`f_end_hz`) over $T = \text{duration} - t_0$, faded in over the first cycle.
- A steering-robot lag ($\tau_s = 0.05$ s) sits between $\delta_{sw}$ and the logged angle; the Pacejka tyre gives ~3 % less $a_y$ than the linear model at 4 m/s².

**Slow ramp (`slow_ramp`).** Slow triangle wave (`amplitude_deg`, `rate_degs`) so inertia and damping stay small and torque mostly exposes $k_{tb}$ and $T_{fric}$.

**EPS torques (hands off).** In open-loop scenarios `Steering torque` = 0, and the motor supplies the column torque needed to track $\delta$, sent $\tau_d$ early:

```math
T_{EPS}(t) = J_c\,\ddot\delta + B_c\,\dot\delta + k_{tb}\,\delta + T_{fric}\,\mathrm{sign}(\dot\delta) \quad \text{evaluated at } t + \tau_d
```

Closed-loop scenarios (`lane_keep`, `driver_override`) use the two-mass column with driver torque and tyre aligning torque.

## Make a new scenario

Add to `script/sim/configs/`:

- `<scenario>.yaml` — how the car is driven
- `<scenario>-disturbance.csv` — faults over time

`vehicle-true.csv` (the car) is shared. Full schemas: [FILE-FORMATS.md](FILE-FORMATS.md).

## Test

```bash
pytest tests/test_sim.py
```
