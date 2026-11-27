# Signal Mapping

How the test vehicle's signals (`../data/motion-signal-list.csv`) are named, converted and used. The M12 Log Loader (`script/log_loader/signals.py`, `refs.py`) implements sections 2 and 3.

- 72 signals: 42 `ego` (car sensors) and 30 `gt` (reference instruments). 11 `gt` "Target …" signals are out of scope.
- No real log yet, so the file layout is assumed.

---

## 1. What each estimate relies on

Estimators read `ego` only. "In gt?" says whether the reference log can check it.

| Feature | Estimate | Meaning | Main signals | In gt? |
| --- | --- | --- | --- | --- |
| (a) | `Cf0`, `Cr0` | Base front/rear tyre grip | Steering angle, yaw rate, lateral acc., speed | No |
| (a) | `K_us` | Extra steering needed as cornering gets harder | Steering angle, lateral acc., speed (circle) | No |
| (a) | `Iz` | How hard the car is to spin | Steering angle, yaw rate, lateral acc., speed (step, sweep) | No |
| (a) | `m`, `lf`, `lr`, `i_s` | Mass, axle distances, steering ratio | Measured by hand | No |
| (b) | `vy`, `β` | Sideways speed / slide angle | Lateral acc., yaw rate, speed, wheel speeds, steering | Yes |
| (b) | `φ_b` | Road bank | Lateral acc., yaw rate, speed | Approx. (gt roll includes body roll) |
| (b) | `θ_g` | Road grade | Longitudinal acc., wheel speeds, road slope | Approx. (gt pitch includes body pitch) |
| (b) | `b_r` | Yaw-rate sensor offset | Yaw rate, standstill | Yes |
| (b) | `b_ax`, `b_ay` | Acceleration sensor offsets | Accelerations, standstill | Approx. (gravity in gt unknown) |
| (c) | `Cf/m`, `Cr/m` | Current tyre grip per kg | Steering, yaw rate, lateral acc., speed + (b) states | No |
| (d) | `J_c`, `B_c`, `k_tb`, `T_fric` | Column inertia, damping, stiffness, friction | Steering angle/speed, steering torque, motor torque | No |
| (d) | `τ_d`, `f_bw`, `δ_rate` | Actuator delay, bandwidth, rate limit | Motor torque, steering angle | No |
| (e) | `T_driver`, hands-on | Driver's torque on the wheel | Steering torque, motor torque, steering, speed | No (ECU driver torque is an estimate, not a reference) |

The driver model's own parameters (preview, arm stiffness) are set in the simulator config, not estimated.

---

## 2. CSV signal → code name

Inside the code everything is SI (angles in rad). The UI shows degrees.

### `ego`

| CSV signal | Code name | CSV unit | Conversion | Hz | Resampling |
| --- | --- | --- | --- | --- | --- |
| Vehicle speed | `v` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front left wheel speed | `v_fl` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front right wheel speed | `v_fr` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Rear left wheel speed | `v_rl` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Rear right wheel speed | `v_rr` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front left wheel angular speed | `w_fl` | rad/s | — | 50 | Linear |
| Front right wheel angular speed | `w_fr` | rad/s | — | 50 | Linear |
| Rear left wheel angular speed | `w_rl` | rad/s | — | 50 | Linear |
| Rear right wheel angular speed | `w_rr` | rad/s | — | 50 | Linear |
| Front motor speed | `w_m` | rpm | → rad/s | 100 | Linear |
| Odometer | `odo` | cm | ÷ 100 → m | 50 | Linear |
| Front left wheel rotation counter | `n_fl` | count | — | 50 | Hold |
| Front right wheel rotation counter | `n_fr` | count | — | 50 | Hold |
| Rear left wheel rotation counter | `n_rl` | count | — | 50 | Hold |
| Rear right wheel rotation counter | `n_rr` | count | — | 50 | Hold |
| Front left wheel direction | `dir_fl` | state | — | 50 | Hold |
| Front right wheel direction | `dir_fr` | state | — | 50 | Hold |
| Rear left wheel direction | `dir_rl` | state | — | 50 | Hold |
| Rear right wheel direction | `dir_rr` | state | — | 50 | Hold |
| Standstill | `standstill` | flag | — | 50 | Hold |
| Longitudinal acceleration, raw | `a_x` | m/s2 | — | 100 | Linear |
| Longitudinal acceleration, filtered | `a_x_filt` | m/s2 | — | 100 | Linear |
| Lateral acceleration, raw | `a_y` | m/s2 | — | 100 | Linear |
| Lateral acceleration, filtered | `a_y_filt` | m/s2 | — | 100 | Linear |
| Yaw rate, raw | `r` | deg/s | → rad/s | 100 | Linear |
| Yaw rate, filtered | `r_filt` | deg/s | → rad/s | 100 | Linear |
| Road slope | `theta_ecu` | % | percent → angle in rad | 50 | Linear |
| Steering wheel angle | `delta_sw` | deg | → rad | 100 | Linear |
| Steering wheel speed | `delta_sw_dot` | deg/s | → rad/s | 100 | Linear |
| Steering torque | `T_sens` | Nm | — | 100 | Linear |
| Driver steering torque | `T_driver_ecu` | Nm | — | 50 | Linear |
| Steering motor torque | `T_EPS` | Nm | — | 50 | Linear |
| Accelerator pedal position | `pedal_acc` | % | — | 100 | Linear |
| Brake pedal position | `pedal_brk` | % | — | 50 | Linear |
| Brake pedal travel | `pedal_brk_travel` | mm | — | 50 | Linear |
| Front motor torque | `T_m` | Nm | — | 100 | Linear |
| Friction brake torque, all wheels | `T_brk` | Nm | — | 25 | Linear |
| Master cylinder pressure | `p_mc` | bar | — | 50 | Linear |
| Front left wheel brake pressure, estimated | `p_fl` | bar | — | 50 | Linear |
| Front right wheel brake pressure, estimated | `p_fr` | bar | — | 50 | Linear |
| Rear left wheel brake pressure, estimated | `p_rl` | bar | — | 50 | Linear |
| Rear right wheel brake pressure, estimated | `p_rr` | bar | — | 50 | Linear |

### `gt`

All 100 Hz, linear resampling (yaw is unwrapped first).

| CSV signal | Code name | CSV unit | Conversion |
| --- | --- | --- | --- |
| Ego X position | `gt_x` | m | — |
| Ego Y position | `gt_y` | m | — |
| Ego speed | `gt_v` | m/s | — |
| Ego forward velocity | `gt_vx` | m/s | — |
| Ego lateral velocity | `gt_vy` | m/s | — |
| Ego vertical velocity | `gt_vz` | m/s | — |
| Ego lateral speed relative to the line | `gt_vy_line` | m/s | — |
| Ego forward acceleration | `gt_ax` | m/s2 | — |
| Ego lateral acceleration | `gt_ay` | m/s2 | — |
| Ego vertical acceleration | `gt_az` | m/s2 | — |
| Ego roll | `gt_roll` | deg | → rad |
| Ego pitch | `gt_pitch` | deg | → rad |
| Ego yaw | `gt_yaw` | deg | → rad |
| Ego roll rate | `gt_roll_rate` | deg/s | → rad/s |
| Ego yaw rate | `gt_yaw_rate` | deg/s | → rad/s |
| Steering robot command | `gt_robot_cmd` | deg | → rad |
| Steering robot angle | `gt_robot_angle` | deg | → rad |
| Steering robot speed | `gt_robot_speed` | deg/s | → rad/s |
| Steering robot acceleration | `gt_robot_accel` | deg/s2 | → rad/s² |

### Dropped on load

All "Target …" signals, distances/speeds relative to target, and Time to collision.

### Notes

- Steering wheel angle is the handwheel angle. Divide by the steering ratio for the road-wheel angle.
- Estimators use raw `a_x`, `a_y`, `r`. The filtered versions have unknown delay.
- Not in the list, kept if present: camera `c0`, `c1`; controller request `T_req`.
- Tyre aligning torque has no signal; it is computed.

---

## 3. Reference columns

M12 makes these from `gt` for scoring.

| Column | From | Tier | Caveat |
| --- | --- | --- | --- |
| `vy_ref` | `gt_vy` | Direct | Measuring point and sign to confirm |
| `beta_ref` | `gt_vy` and `gt_vx` | Direct | Empty below 1 m/s |
| `r_ref` | `gt_yaw_rate` | Direct | |
| `b_r_ref` | `r` minus `gt_yaw_rate` | Direct | Includes any clock offset |
| `bank_ref` | `gt_roll` | Approximate | Bank + body roll |
| `grade_ref` | `gt_pitch` | Approximate | Grade + body pitch |
| `ax_ref` | `gt_ax` | Approximate | Gravity in gt unknown |
| `ay_ref` | `gt_ay` | Approximate | Gravity in gt unknown |
| `b_ax_ref` | `a_x` minus `gt_ax` | Approximate | May include gravity from slope |
| `b_ay_ref` | `a_y` minus `gt_ay` | Approximate | May include gravity from bank |

No reference on current real data for: driver torque, hands-on, tyre grip ratios, and all parameters. Only the simulator provides these.

A **simulator truth** file (`t` + any `_ref` column) replaces the `gt`-derived column and counts as Direct.

| Tier | UI label | Shows |
| --- | --- | --- |
| Direct or truth | `Reference` | Pass / Fail |
| Approximate | `Approximate reference` | Value only |
| None | `No reference` | Estimate only |

### Checking parameters without a reference

(a), (c), (d) parameters have no reference on real data. Instead, run the model on `ego` inputs and compare its output with `gt`:

| Part | Model output | Compared with | Tier |
| --- | --- | --- | --- |
| (a), (c) | yaw rate | `gt_yaw_rate` | Reference |
| (a), (c) | `vy` | `gt_vy` | Reference |
| (a), (c) | `a_y` | `gt_ay` | Approximate |
| (d) | steering angle | `gt_robot_angle` | Reference, if both share a zero |

A good match doesn't prove each parameter: errors can cancel.

---

## 4. ECU baselines

Shown as overlays labelled "ECU baseline, not reference". Never scored.

| Baseline | From | Shown with |
| --- | --- | --- |
| `grade_ecu` | Road slope | grade, tab (b) |
| `T_driver_ecu` | Driver steering torque | driver torque, tab (e) |
