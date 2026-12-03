# Simulator file formats (M10)

```
IN (we choose)                  OUT (simulator writes)
<scenario>.yaml ──────────┐   ┌─► <scenario>-ego.csv        car sensors, noisy
vehicle-true.csv ─────────┼─► ┼─► <scenario>-gt.csv         reference instruments, clean
<scenario>-disturbance ───┘   ├─► <scenario>-sim-truth.csv  answer key
                              ├─► vehicle-measured.csv      input for (a)
                              ├─► vehicle-reference.csv     scoring for (a), (d)
                              └─► closed-loop + handwheel   lane_keep only
```

We only choose conditions. Motion is computed by the physics, never typed in.

---

## Inputs

### `<scenario>.yaml` — how the car is driven

```yaml
seed: 42                 # same seed → identical files
dt: 0.01                 # 10 ms step
duration_s: 60

scenario:
  type: circle
  radius_m: 100
  v_start_kmh: 20
  v_end_kmh: 80          # speed ramps up slowly
  standstill_s: 0        # optional: seconds at rest first

sensors:                 # noise only; offsets are in the disturbance file
  noise_std:
    yaw_rate_degs: 0.05
    ay: 0.05
    ax: 0.05
    speed_kmh: 0.1
    swa_deg: 0.1
    torque_Nm: 0.02
  road_slope_error_pct: 0.5

outputs:
  camera_c0c1: false     # not modelled yet
  T_req: false
```

Every scenario needs `type`, `v_start_kmh`, `v_end_kmh`. Extra keys:

| Type | Extra keys | Driving |
| --- | --- | --- |
| `straight` | — | No steering |
| `circle` | `radius_m` | Holds a circle while speeding up |
| `step_steer` | `ay_target`, `t_start`, `rate_degs`, `hold_s` | Quick steer, hold, release |
| `sine_sweep` | `ay_target`, `t_start`, `f_start_hz`, `f_end_hz` | Wavy steering, slow to fast |
| `slow_ramp` | `amplitude_deg`, `rate_degs`, `t_start` | Slow left-right triangle |
| `lane_keep` | `lane_offset_m`, `curve_start_m`, `radius_m` + `driver:` and `eps:` blocks | Simulated driver keeps a lane |

For `step_steer` and `sine_sweep`, the steering size is chosen to reach `ay_target` (sideways acceleration).

`lane_keep` extra blocks:

```yaml
driver:              # simulated driver; set here, never learned from logs
  t_near_s: 0.5      # looks this far ahead for position
  t_far_s: 2.0       # and this far for the coming curve
  k_near: 6.0
  k_far: 4.0
  k_arm: 30.0        # arm stiffness, Nm/rad
  B_arm: 1.0         # arm damping
  tau_arm: 0.15      # reaction lag, s
  tau_hands: 0.1     # grab / let go smoothly, not instantly
eps:
  assist_gain: 0.5   # keep below ~0.8, or the column becomes unstable
  lka_k_offset: 5.0  # lane-keeping push per m off centre
  lka_k_heading: 40.0
  lka_max_Nm: 5.0
```

### `vehicle-true.csv` — the true car

Shared by all scenarios. Estimators never read it; the measured and reference files are cut from it.

| Group | Parameters |
| --- | --- |
| Body | `m` 1600 kg, `Iz` 2800 kg·m², `lf` 1.2 m, `lr` 1.6 m, `h_cg` 0.55 m, `track` 1.6 m |
| Steering | `steering_ratio` 15 |
| Tyres | `Cf` 80000, `Cr` 90000 N/rad; `pacejka_C`, `pacejka_D`, `pacejka_E` (curve shape) |
| Roll | `roll_stiffness` 60000 N·m/rad |
| Drivetrain | `wheel_radius` 0.33 m, `gear_ratio` 9 |
| EPS column | `J_c` 0.04, `B_c` 0.4, `k_tb` 2.5, `T_fric` 0.8, `tau_d` 0.03 |
| Steering wheel (closed loop) | `J_sw` 0.03, `B_sw` 0.05, `T_fric_sw` 0.1, `k_tbar` 115, `trail_m` 0.03 |

Open-loop scenarios use a single-mass column (what tab (d) fits). `lane_keep` uses a two-part column: steering wheel and lower column joined by a torsion bar.

### `<scenario>-disturbance.csv` — faults over time

One row per change. Values hold until the next row. Each row is also copied into the answer key.

| Column | Unit | Meaning | Feature |
| --- | --- | --- | --- |
| `t` | s | When the change starts | — |
| `bank_deg` | deg | Road bank | (b) |
| `grade_pct` | % | Road grade | (b) |
| `b_r_degs` | deg/s | Yaw-rate sensor offset | (b) |
| `b_ax`, `b_ay` | m/s² | Acceleration sensor offsets | (b) |
| `Cf_scale`, `Cr_scale` | — | Tyre grip multiplier | (c) |
| `m_add_kg` | kg | Added load | (c) |
| `hands_on` | 0/1 | Driver holds the wheel (optional, closed loop) | (e) |

```
t,bank_deg,grade_pct,b_r_degs,b_ax,b_ay,Cf_scale,Cr_scale,m_add_kg,hands_on
0.0,0.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
30.0,2.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
```

---

## Outputs

All time series: `t` in seconds, 100 Hz. Slower signals (50/25 Hz) hold their last value. Not modelled → empty.

| File | Content |
| --- | --- |
| `<scenario>-ego.csv` | 42 car sensor signals, real names and units (see `docs/signal-mapping.md`). True value + offset + gravity from road tilt + noise |
| `<scenario>-gt.csv` | 19 reference signals, no noise. "Target …" signals left out |
| `<scenario>-sim-truth.csv` | Answer key in SI: `beta_ref`, `vy_ref`, `bank_ref`, `grade_ref`, `b_r_ref`, `b_ax_ref`, `b_ay_ref`, `Cf_m_ref`, `Cr_m_ref`, `K_us_ref`, `T_sens_ref`, `T_EPS_ref`, `T_aligning_ref`, `T_driver_ref`, `hands_on_ref` |
| `long_drive/long_drive-{ego,gt,sim-truth}.csv` | The long drive as one scenario: its segments' logs joined in drive order, like one real log. Time runs on across segments; an extra `Segment` column names each row's segment, and a column only some segments have is empty in the others. Written by "Run simulator" (also `long_drive_kstep/`) |
| `<scenario>-closed-loop.csv` | `t, T_driver_model, T_EPS, lateral_offset` (`lane_keep` only) |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` |
| `vehicle-reference.csv` | `Cf0`, `Cr0`, `Iz`, `K_us`, true `steering_ratio`, `delta_off` (0: no sensor offset), EPS column and steering-wheel values |

---

## `ego` vs `gt` vs `sim-truth`

Think of weighing a person:

| File | Analogy | In this project |
| --- | --- | --- |
| `ego` | Bathroom scale: cheap, a bit off → 61.5 kg | Car sensors, with noise and offsets |
| `gt` | Hospital scale, person still in clothes → 61.0 kg | Accurate test instruments |
| `sim-truth` | Body weight without clothes → 60.0 kg | The answer only the simulator knows |

On a 2° banked road: `gt` roll says 2.3° (bank + body lean), `sim-truth` says 2.0° (the road alone).

`sim-truth` is only needed where `gt` is mixed (bank, grade) or blind (sensor offsets, tyre grip, driver torque). Where `gt` is clean, like yaw rate, it already is the answer.

## Optional driver intervention signals

In closed-loop exports, `hands_on_ref` is the scheduled grip command and `driver_grip_ref` is the simulated arm coupling after grip lag (0 to 1).
With `outputs.lka_overlay: true`, ego includes `Applied LKA overlay torque (Nm)`, the signed lane-keeping component after EPS delay, positive left. Total motor torque also includes basic assist.
The optional disturbance column `driver_target_offset_m` moves the driver's preview path in metres (positive left); LKA continues tracking the original centre line. Simulator truth includes `override_ref` for scoring the scheduled nonzero offset.
