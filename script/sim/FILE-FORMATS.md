# Workflow of the simulation script (M10)
```markdown
INPUT (conditions we choose)              OUTPUT (what the simulator writes)
circle.yaml ─────────────┐           		   ┌──► circle-gt.csv          19 cols, real gt format, no noise
vehicle-true.csv ────────┼─► simulation-module ───► circle-ego.csv         42 cols, true + bias + bank/grade + noise
circle-disturbance.csv ──┘         			   ├──► circle-sim-truth.csv   answers for scoring (simulator only)
			                                   ├──► vehicle-measured.csv   m, lf, lr, i_s → input of tab (a)
			                                   ├──► vehicle-reference.csv  Cf0, Cr0, Iz, K_us, J_c, B_c, k_tb, T_fric, tau_d, J_sw, … → scoring of tabs (a), (d)
			                                   └──► lane_keep-closed-loop.csv  t, T_driver_model, T_EPS, lateral_offset (closed loop only)
```

Steps inside simulate.py:
1. Read the 3 inputs. Fix the random generator with `seed`.
2. Every 10 ms, solve the physics (bicycle + Pacejka + roll + bank) with the driving input from
   `circle.yaml`, the vehicle from `vehicle-true.csv` and the conditions active at that time in
   `circle-disturbance.csv`. Result: the true state (v, r, a_x, a_y, vx, vy, β, roll, δ_sw, …).
3. Write the true state through 3 views: gt (reference instrument), ego (production sensors),
   sim-truth (answers). Split `vehicle-true.csv` into the measured and reference files.

Key rule: we only choose conditions (driving input, vehicle, disturbances). Results such as
`vy`, `β`, `K_us` are computed by the physics, never typed in.

Same config + same seed → identical files (FR-S5).

---

## Input files

### circle.yaml
- How the car is driven, plus seed and sensor noise. Nothing about the vehicle or faults.

```yaml
seed: 42                       # same seed → identical files (FR-S5)
dt: 0.01                       # 10 ms step
duration_s: 60

scenario:
  type: circle                 # straight | circle | step_steer | sine_sweep
  radius_m: 100                # ISO 4138 constant radius; a simple path controller steers to hold it
  v_start_kmh: 20
  v_end_kmh: 80                # speed ramps up slowly (quasi steady state)
  standstill_s: 0              # optional: seconds at rest before the ramp

sensors:                       # noise only; biases are in circle-disturbance.csv
  noise_std:
    yaw_rate_degs: 0.05
    ay: 0.05                   # m/s²
    ax: 0.05                   # m/s²
    speed_kmh: 0.1
    swa_deg: 0.1
    torque_Nm: 0.02            # Steering torque and Steering motor torque
  road_slope_error_pct: 0.5    # ECU Road slope estimate error

outputs:
  camera_c0c1: false           # FR-S7: write only when true (not modelled yet: true is an error)
  T_req: false
```

Scenario keys by type. Every type needs `type`, `v_start_kmh`, `v_end_kmh`; `standstill_s` is optional (default 0).

| Type | Extra keys | Driving input |
|---|---|---|
| `straight` | – | Zero steering; speed 0 for `standstill_s`, then a linear ramp |
| `circle` | `radius_m` | ISO 4138: path controller holds the radius, speed ramps |
| `step_steer` | `ay_target`, `t_start`, `rate_degs`, `hold_s` | ISO 7401 step: 0 until `t_start`, ramp at `rate_degs` to the amplitude, hold `hold_s`, ramp back to 0 |
| `sine_sweep` | `ay_target`, `t_start`, `f_start_hz`, `f_end_hz` | ISO 7401 sweep: linear chirp from `f_start_hz` at `t_start` to `f_end_hz` at `duration_s`, amplitude fades in over the first cycle |
| `slow_ramp` | `amplitude_deg`, `rate_degs`, `t_start` | EPS slow ramp: triangle 0 → +A → −A → 0 at `rate_degs`, repeated from `t_start` to the end of the run |

`step_steer`, `sine_sweep` and `slow_ramp` are open loop: the steering depends on time only. `slow_ramp` takes its amplitude as typed (`amplitude_deg`); the ISO 7401 ones size it from `ay_target`. Set `v_start_kmh` = `v_end_kmh` (> 0) for constant speed. The amplitude is the steering wheel angle that gives `ay_target` in steady state on the linear bicycle model:

$$\delta_{sw} = i_s \, \frac{a_{y,\mathrm{target}} \, (L + K_{us} v^2)}{v^2}$$

The Pacejka curve makes the real steady-state `a_y` a little lower (about 3 % at 4 m/s²), and in the sweep the `a_y` peaks drop as frequency rises.

```yaml
scenario:                      # step_steer.yaml
  type: step_steer
  v_start_kmh: 80
  v_end_kmh: 80
  ay_target: 4.0               # m/s²
  t_start: 2.0                 # s of straight driving first
  rate_degs: 400               # ISO 7401: 200–500 deg/s
  hold_s: 4.0
```

```yaml
scenario:                      # sine_sweep.yaml
  type: sine_sweep
  v_start_kmh: 80
  v_end_kmh: 80
  ay_target: 4.0
  t_start: 2.0
  f_start_hz: 0.2
  f_end_hz: 2.0                # reached at duration_s
```

```yaml
scenario:                      # lane_keep.yaml, closed loop: driver + EPS + vehicle (FR-S6)
  type: lane_keep
  v_start_kmh: 80
  v_end_kmh: 80
  lane_offset_m: 0.5           # start left of the lane centre
  curve_start_m: 250           # straight lane, then a left curve from here on
  radius_m: 300
driver:                        # M8, set here, never fitted to logs (FR-E1, FR-E2)
  t_near_s: 0.5                # near preview point, s ahead
  t_far_s: 2.0                 # far preview point, s ahead
  k_near: 6.0                  # wheel angle per rad of near-point angle
  k_far: 4.0                   # wheel angle per rad of far-point angle
  k_arm: 30.0                  # arm stiffness, Nm/rad
  B_arm: 1.0                   # arm damping, Nm·s/rad
  tau_arm: 0.15                # arm reaction lag, s
  tau_hands: 0.1               # grab / let go of the wheel over ~0.3 s, not in one step
eps:
  assist_gain: 0.5             # motor Nm per torsion bar Nm
  lka_k_offset: 5.0            # lane-keeping Nm per m of offset
  lka_k_heading: 40.0          # lane-keeping Nm per rad of heading error
  lka_max_Nm: 5.0
```

How the driver steers, from the eyes to the hands:

$$\delta_{des} = k_{near}\,\theta_{near} + k_{far}\,\theta_{far}$$

$$\tau_{arm}\,\dot\delta_{arm} = \delta_{des} - \delta_{arm}$$

$$\tau_{hands}\,\dot g = \text{hands\_on} - g$$

$$T_{driver} = g\cdot\left[k_{arm}\,(\delta_{arm} - \theta_{sw}) - B_{arm}\,\dot\theta_{sw}\right]$$

- $\theta_{near}$, $\theta_{far}$: angles from the car heading to the lane centre `t_near_s` and `t_far_s` ahead. The near point fixes the offset, the far point anticipates the curve.
- $k_{arm}$, $B_{arm}$: the arm is a spring and a damper between the wanted angle and the wheel.
- $g$ is the grip, 0 to 1. It follows the 0/1 `hands_on` schedule with lag `tau_hands`, so the hand lets go over about 0.3 s. Letting go in one step rings the torsion bar at about 10 Hz (up to 3 Nm with no hands on), which M9 would read as hands on. `hands_on_ref` stays the 0/1 schedule: the moment the driver decides.
- Hands off, $\delta_{arm}$ rests at the wheel angle, so grabbing the wheel again gives no torque step.

The EPS motor command, applied `tau_d` later:

$$T_{EPS} = \text{assist\_gain}\cdot T_{sens} + \mathrm{clip}\left(-k_{off}\,y - k_{\psi}\,\psi_{err},\ \pm\text{lka\_max\_Nm}\right)$$

With `tau_d = 30 ms`, `assist_gain` above about 0.8 makes the hands-off column unstable.

### vehicle-true.csv
- The full true vehicle. The simulator needs all of it; estimators never read it.
- `vehicle-measured.csv` and `vehicle-reference.csv` are cut out of this file.
- No `pacejka_B`: the simulator sets `B` per axle so the tyre curve's slope at zero slip equals `Cf` / `Cr` exactly. `Cf`, `Cr` stay the true values tab (a) is scored against; C, D, E shape the nonlinear range.

| parameter | value | unit |
|---|---|---|
| `m` | 1600 | kg |
| `Iz` | 2800 | kg·m² |
| `lf` | 1.2 | m |
| `lr` | 1.6 | m |
| `steering_ratio` | 15.0 | – |
| `Cf` | 80000 | N/rad |
| `Cr` | 90000 | N/rad |
| `pacejka_C` | 1.9 | – |
| `pacejka_D` | 1.0 | – |
| `pacejka_E` | 0.97 | – |
| `roll_stiffness` | 60000 | N·m/rad |
| `h_cg` | 0.55 | m |
| `track` | 1.6 | m |
| `wheel_radius` | 0.33 | m |
| `gear_ratio` | 9.0 | – |
| `J_c` | 0.04 | kg·m² |
| `B_c` | 0.4 | Nm·s/rad |
| `k_tb` | 2.5 | Nm/rad |
| `T_fric` | 0.8 | Nm |
| `tau_d` | 0.03 | s |
| `J_sw` | 0.03 | kg·m² |
| `B_sw` | 0.05 | Nm·s/rad |
| `T_fric_sw` | 0.1 | Nm |
| `k_tbar` | 115 | Nm/rad |
| `trail_m` | 0.03 | m |

Two column models use these numbers:

- **Open loop (1 mass, `eps.py`):** `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`. `k_tb` is a spring to ground that stands in for torsion bar + tyre. Tab (d) fits this model.
- **Closed loop (2 masses, `column.py`):** the steering wheel sits above the torsion bar, the lower column (motor, rack) below it. `J_c`, `B_c`, `T_fric` are the lower part. `k_tb` is not used.

$$J_{sw}\,\ddot\theta_{sw} = T_{driver} - T_{sens} - B_{sw}\,\dot\theta_{sw} - T_{fric,sw}\,\mathrm{sign}(\dot\theta_{sw})$$

$$J_c\,\ddot\theta_c = T_{sens} + T_{EPS} - T_{aligning} - B_c\,\dot\theta_c - T_{fric}\,\mathrm{sign}(\dot\theta_c)$$

$$T_{sens} = k_{tbar}\,(\theta_{sw} - \theta_c), \qquad T_{aligning} = \frac{F_{yf}\cdot \text{trail}}{i_s}$$

The first line gives M9 the driver torque from the steering wheel part alone:

$$T_{driver} = T_{sens} + J_{sw}\,\ddot\theta_{sw} + B_{sw}\,\dot\theta_{sw} + T_{fric,sw}\,\mathrm{sign}(\dot\theta_{sw})$$

### circle-disturbance.csv
- Conditions over time: road, sensor biases, parameter changes, driver hands.
- One row per change point. Values hold until the next row.
- Each row is also the answer for scoring: it is copied into `circle-sim-truth.csv`.

| Column | Unit | Meaning | Part |
|---|---|---|---|
| `t` | s | time the change starts | – |
| `bank_deg` | deg | road bank | (b) |
| `grade_pct` | % | road grade | (b) |
| `b_r_degs` | deg/s | yaw-rate sensor bias | (b) |
| `b_ax` | m/s² | `a_x` sensor bias | (b) |
| `b_ay` | m/s² | `a_y` sensor bias | (b) |
| `Cf_scale` | – | multiplier on `Cf` (tyre wear, road) | (c) |
| `Cr_scale` | – | multiplier on `Cr` | (c) |
| `m_add_kg` | kg | added load (passengers, luggage) | (c) |
| `hands_on` | 0/1 | driver holds the wheel (closed loop only). Optional column, default 0. `lane_keep`: off 0–3 s, on 3–25 s, off 25–31 s, on from 31 s | (e) |

Example: yaw-rate bias from the start, road bank 2° from t = 30 s.

```
t,bank_deg,grade_pct,b_r_degs,b_ax,b_ay,Cf_scale,Cr_scale,m_add_kg,hands_on
0.0,0.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
30.0,2.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
```

---

## Output files

Common rules:
- Time column is `t`, in seconds, on a 10 ms grid (100 Hz).
- `ego` and `gt` column names are copied exactly from `data/motion-signal-list.csv`. Names that contain a comma (e.g. `"Yaw rate, raw"`) must be quoted in the CSV.
- Signals with a real rate below 100 Hz (50 Hz, 25 Hz) are written on the 100 Hz grid and hold their last value between updates.
- Not modelled yet → `NaN`. Physically zero (e.g. no braking) → `0`.
- `ego` and `gt` look exactly like test-vehicle logs (FR-S4, FR-S7). Values only the simulator knows go in `circle-sim-truth.csv`, never as extra `ego` or `gt` columns.
- The three time-series files are three views of the same true state. They are not a split of one list of signals.

### circle-ego.csv
- What the ECU sees: `t` + 42 signals, real names, units and rates.
- True value + sensor bias (from the disturbance file) + gravity leak `g·sin(bank / grade)` + noise (from the yaml).
- This is the only file the estimators read.

| # | Column | Unit | Hz | How the simulator makes it | When |
|---|---|---|---|---|---|
| 1 | `Vehicle speed` | km/h | 50 | `v` + noise | W1 |
| 2 | `Front left wheel speed` | km/h | 50 | `v − r·track/2` + noise | W1 |
| 3 | `Front right wheel speed` | km/h | 50 | `v + r·track/2` + noise | W1 |
| 4 | `Rear left wheel speed` | km/h | 50 | `v − r·track/2` + noise | W1 |
| 5 | `Rear right wheel speed` | km/h | 50 | `v + r·track/2` + noise | W1 |
| 6 | `Front left wheel angular speed` | rad/s | 50 | wheel speed / `wheel_radius` | W1 |
| 7 | `Front right wheel angular speed` | rad/s | 50 | wheel speed / `wheel_radius` | W1 |
| 8 | `Rear left wheel angular speed` | rad/s | 50 | wheel speed / `wheel_radius` | W1 |
| 9 | `Rear right wheel angular speed` | rad/s | 50 | wheel speed / `wheel_radius` | W1 |
| 10 | `Front motor speed` | rpm | 100 | front wheel angular speed × `gear_ratio` | W1 |
| 11 | `Odometer` | cm | 50 | integral of `v` | W1 |
| 12 | `Front left wheel rotation counter` | count | 50 | integral of wheel angle | W1 |
| 13 | `Front right wheel rotation counter` | count | 50 | integral of wheel angle | W1 |
| 14 | `Rear left wheel rotation counter` | count | 50 | integral of wheel angle | W1 |
| 15 | `Rear right wheel rotation counter` | count | 50 | integral of wheel angle | W1 |
| 16 | `Front left wheel direction` | state | 50 | constant "forward" | W1 |
| 17 | `Front right wheel direction` | state | 50 | constant "forward" | W1 |
| 18 | `Rear left wheel direction` | state | 50 | constant "forward" | W1 |
| 19 | `Rear right wheel direction` | state | 50 | constant "forward" | W1 |
| 20 | `Standstill` | flag | 50 | `v < 0.1 m/s` | W1 |
| 21 | `Longitudinal acceleration, raw` | m/s² | 100 | true `a_x` + `g·sin(grade)` + `b_ax` + noise | W1 |
| 22 | `Longitudinal acceleration, filtered` | m/s² | 100 | low-pass of #21 | W1 |
| 23 | `Lateral acceleration, raw` | m/s² | 100 | true `a_y` + `g·sin(bank)` + `b_ay` + noise | W1 |
| 24 | `Lateral acceleration, filtered` | m/s² | 100 | low-pass of #23 | W1 |
| 25 | `Yaw rate, raw` | deg/s | 100 | true `r` + `b_r` + noise | W1 |
| 26 | `Yaw rate, filtered` | deg/s | 100 | low-pass of #25 | W1 |
| 27 | `Road slope` | % | 50 | true grade + `road_slope_error_pct` (ECU estimate) | W1 |
| 28 | `Steering wheel angle` | deg | 100 | `θ_sw` + noise | W1 |
| 29 | `Steering wheel speed` | deg/s | 100 | derivative of `θ_sw` | W1 |
| 30 | `Steering torque` | Nm | 100 | torsion bar torque `T_sens` + noise (0 in open loop: hands off) | W2, W3 |
| 31 | `Driver steering torque` | Nm | 50 | ECU estimate of driver torque = `T_sens`. A baseline, not the truth: no wheel inertia, damping or friction | W2, W3 |
| 32 | `Steering motor torque` | Nm | 50 | `T_EPS` + noise. Open loop from `eps.py`, closed loop from the EPS controller | W2, W3 |
| 33 | `Accelerator pedal position` | % | 100 | from the speed controller | W1 |
| 34 | `Brake pedal position` | % | 50 | 0 (no braking in circle) | W1 |
| 35 | `Brake pedal travel` | mm | 50 | 0 | W1 |
| 36 | `Front motor torque` | Nm | 100 | from the longitudinal model | W1 |
| 37 | `Friction brake torque, all wheels` | Nm | 25 | 0 | W1 |
| 38 | `Master cylinder pressure` | bar | 50 | 0 | W1 |
| 39 | `Front left wheel brake pressure, estimated` | bar | 50 | 0 | W1 |
| 40 | `Front right wheel brake pressure, estimated` | bar | 50 | 0 | W1 |
| 41 | `Rear left wheel brake pressure, estimated` | bar | 50 | 0 | W1 |
| 42 | `Rear right wheel brake pressure, estimated` | bar | 50 | 0 | W1 |

Week 1 priority: #1–5, #20, #21, #23, #25, #27, #28 (needed by (a) and (b)). The other columns only need the right shape.

### circle-gt.csv
- What the reference instrument measures: `t` + 19 ego-related gt signals, all at 100 Hz, no bias, no noise in the simulator.
- A real gt log has 30 signals (19 ego + 11 `Target …`). Target signals describe another car (e.g. a lead vehicle for AEB/ACC tests); no part of this topic uses them, so they are omitted (or written as `NaN`).

| # | Column | Unit | How the simulator makes it |
|---|---|---|---|
| 1 | `Ego X position` | m | integrated position |
| 2 | `Ego Y position` | m | integrated position |
| 3 | `Ego speed` | m/s | `√(vx² + vy²)` |
| 4 | `Ego forward velocity` | m/s | `vx` |
| 5 | `Ego lateral velocity` | m/s | `vy` |
| 6 | `Ego vertical velocity` | m/s | 0 (no vertical DoF) |
| 7 | `Ego lateral speed relative to the line` | m/s | `NaN` in circle (no lane); used in lane change |
| 8 | `Ego forward acceleration` | m/s² | true `a_x` |
| 9 | `Ego lateral acceleration` | m/s² | true `a_y` |
| 10 | `Ego vertical acceleration` | m/s² | 0 |
| 11 | `Ego roll` | deg | bank + body roll |
| 12 | `Ego pitch` | deg | grade (+ body pitch if modelled) |
| 13 | `Ego yaw` | deg | integral of `r` |
| 14 | `Ego roll rate` | deg/s | derivative of roll |
| 15 | `Ego yaw rate` | deg/s | true `r` |
| 16 | `Steering robot command` | deg | steering wheel angle requested by the path controller |
| 17 | `Steering robot angle` | deg | true `δ_sw`, no noise |
| 18 | `Steering robot speed` | deg/s | derivative of #17 |
| 19 | `Steering robot acceleration` | deg/s² | derivative of #18 |

### circle-sim-truth.csv
- The answers, simulator only: `t` + `_ref` columns, SI units (rad, rad/s, m/s, m/s²), 100 Hz.
- Two sources:
  - Copied from `circle-disturbance.csv` (what we injected): bank, grade, biases, `Cf/m`, `Cr/m`.
  - Computed by the physics (what we could not type in): `vy`, `β`, `K_us`.
- A column here replaces the one M12 would derive from gt, and counts as the `Reference` tier. Example: gt `Ego roll` = bank + body roll (approximate); `bank_ref` here is the road bank alone (exact).

| # | Column | Unit | Meaning | Source | Part | When |
|---|---|---|---|---|---|---|
| 1 | `beta_ref` | rad | true sideslip angle at CoG | physics | (b) | W1 |
| 2 | `vy_ref` | m/s | true lateral velocity at CoG | physics | (b) | W1 |
| 3 | `bank_ref` | rad | road bank only (no body roll) | disturbance | (b) | W1 |
| 4 | `grade_ref` | rad | road grade only (no body pitch) | disturbance | (b) | W1 |
| 5 | `b_r_ref` | rad/s | injected yaw-rate bias | disturbance | (b) | W1 |
| 6 | `b_ax_ref` | m/s² | injected `a_x` bias | disturbance | (b) | W1 |
| 7 | `b_ay_ref` | m/s² | injected `a_y` bias | disturbance | (b) | W1 |
| 8 | `Cf_m_ref` | N/rad/kg | true `Cf/m` at time t | disturbance + vehicle | (c) | W2 |
| 9 | `Cr_m_ref` | N/rad/kg | true `Cr/m` at time t | disturbance + vehicle | (c) | W2 |
| 10 | `K_us_ref` | rad/(m/s²) | true `K_us` at time t | physics | (c) | W2 |
| 11 | `T_sens_ref` | Nm | true torsion bar torque | physics | (e) | W3 |
| 12 | `T_EPS_ref` | Nm | true motor torque, as applied (after `tau_d`) | `eps.py` | (e) | W3 |
| 13 | `T_aligning_ref` | Nm | tyre aligning torque at the steering wheel, positive opposes left steering | physics | (e) | W3 |
| 14 | `T_driver_ref` | Nm | true driver hand torque (0 in open loop) | driver model | (e) | W3 |
| 15 | `hands_on_ref` | 0/1 | driver holding the wheel (0 in open loop) | disturbance | (e) | W3 |

Open loop is the 1-mass column: `T_aligning_ref` is the real tyre torque, but `eps.py` does not use it (its `k_tb·δ` stands in for it), so `T_EPS_ref` and `T_aligning_ref` do not balance there. They balance in closed loop.

### lane_keep-closed-loop.csv
- Closed-loop result (FR-S6, AC-10), closed-loop scenarios only. SI units, 100 Hz.

| Column | Unit | Meaning |
|---|---|---|
| `t` | s | time |
| `T_driver_model` | Nm | driver hand torque from the driver model (= `T_driver_ref`) |
| `T_EPS` | Nm | motor torque, as applied |
| `lateral_offset` | m | offset left of the lane centre |

Not here on purpose: the excitation gate. It is a decision made by the estimator (B), not a physical quantity, so it has no true value.

Example row at t = 10 s (circle R = 100 m, 60 km/h, flat road, yaw-rate bias 0.3 deg/s):

    t,beta_ref,vy_ref,bank_ref,grade_ref,b_r_ref,b_ax_ref,b_ay_ref
    10.00,-0.0052,-0.087,0.0,0.0,0.00524,0.02,0.05

Same instant in the other files: gt `Ego yaw rate` = 9.55 deg/s; ego `Yaw rate, raw` ≈ 9.85 deg/s (true + 0.3 bias + noise).

### vehicle-measured.csv
- Cut from `vehicle-true.csv`. Required input for tab (a): measured with workshop equipment, never estimated or scored.

| parameter | value | source |
|---|---|---|
| `m` | 1600 | simulator |
| `lf` | 1.2 | simulator |
| `lr` | 1.6 | simulator |
| `steering_ratio` | 15.0 | simulator |

### vehicle-reference.csv
- Cut from `vehicle-true.csv`. True values of the parameters tabs (a) and (d) estimate, used for Error % and Pass/Fail. Simulator only.

| parameter | value | source |
|---|---|---|
| `Cf0` | 80000 | simulator |
| `Cr0` | 90000 | simulator |
| `Iz` | 2800 | simulator |
| `K_us` | 0.0038 | simulator (computed: `m/L · (lr/Cf − lf/Cr)`) |
| `J_c` | 0.04 | simulator |
| `B_c` | 0.4 | simulator |
| `k_tb` | 2.5 | simulator |
| `T_fric` | 0.8 | simulator |
| `tau_d` | 0.03 | simulator |
| `J_sw` | 0.03 | simulator |
| `B_sw` | 0.05 | simulator |
| `T_fric_sw` | 0.1 | simulator |
| `k_tbar` | 115 | simulator |
| `trail_m` | 0.03 | simulator |

`J_sw`, `B_sw`, `T_fric_sw` are what M9 needs for the steering wheel part (see vehicle-true.csv).

### Small explaination
- About Circle-gt.csv and circle-sim-truth.csv

Think of weighing a person.

| File | Analogy | In this project |
|---|---|---|
| `ego` | Home scale: cheap, slightly off → **61.5 kg** | Production sensors, with noise and bias |
| `gt` | Hospital scale: accurate, but the person still wears clothes → **61.0 kg** | Reference instruments fitted for testing |
| `sim-truth` | Body weight alone, without clothes → **60.0 kg** | The answer only the simulator knows |

- **`gt` is accurate but sometimes mixed.** The hospital scale is not wrong; it just cannot separate the clothes from the body.
- **`sim-truth` exists only when we create the person.** In a game we make a 60 kg character and add 1 kg of clothes, so we know every number. In real life nobody does.

On a banked road:
- `ego`: `Lateral acceleration, raw` is off (gravity leak from the bank + sensor bias).
- `gt`: `Ego roll` = **2.3°**, accurate but bank + body roll together ("body + clothes").
- `sim-truth`: `bank_ref` = **2.0°**, the road alone, known because we set it in the simulator.

`sim-truth` is only needed where `gt` is mixed (bank, grade) or cannot measure at all (sensor biases, `Cf/m`, driver torque). Where `gt` is clean (e.g. yaw rate), `gt` is already the answer.

In short: **`gt`** = the best real-world measurement; a test vehicle has it too. **`sim-truth`** = the answer key; only the simulator has it.
