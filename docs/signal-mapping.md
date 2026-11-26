# Signal Mapping

Maps the test-vehicle signal list (`../data/motion-signal-list.csv`) onto parts (a)–(e). The planned M12 Log Loader implements these rules.

- **72 signals:** 42 `ego` (production sensors), 30 `gt` (ground truth), of which 11 target signals are out of scope.
- **No real log yet:** this is a list of signals, so the file format in Section 3 is an assumption.

---

## 1. What each parameter can be estimated from

- "Signals usable" means physically usable. PRD decisions still apply: `m`, `lf`, `lr`, `i_s` are measured inputs for (a); (c) estimates `Cf/m`, `Cr/m`.
- `gt:` marks a ground truth signal. All other names are `ego`.
- Estimators read `ego` only, so `gt:` entries under "Signals usable" are not used as inputs (open question in the PRD).

### (a) Nominal parameters (offline, test track)

| Parameter to estimate | Meaning | Signals usable to estimate it | In ground truth? |
| --- | --- | --- | --- |
| `m` (mass) | How heavy the car is | Front motor torque, Front motor speed, Front/Rear wheel angular speed, Friction brake torque all wheels, Longitudinal acceleration raw, Road slope | ❌ No |
| `Iz` (yaw inertia) | How hard the car is to spin about its vertical axis | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed (transient sections: step-steer, sine sweep) | ❌ No |
| `lf`, `lr` (CoG position) | Distance from the centre of gravity to the front / rear axle | Not enough from signals: lateral data only gives a ratio, axle weighing is needed | ❌ No |
| `Cf0`, `Cr0` (cornering stiffness) | Tyre side grip per unit slip angle, as built | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed (offline, gt: Ego lateral velocity could be added) | ❌ No |
| `i_s` (steering ratio) | Steering wheel angle ÷ road-wheel angle | Steering wheel angle, Yaw rate raw, Vehicle speed (low-speed circle) | ❌ No |
| `K_us` (understeer gradient) | How much extra steering the car needs as cornering gets harder | Steering wheel angle, Lateral acceleration raw, Vehicle speed (ISO 4138 steady-state circle) | ❌ No (can only be cross-checked with gt: Ego lateral acceleration + gt: Steering robot angle) |

### (b) Online states

| Parameter to estimate | Meaning | Signals usable to estimate it | In ground truth? |
| --- | --- | --- | --- |
| `vy` (lateral velocity) | Sideways speed of the car | Lateral acceleration raw, Yaw rate raw, Vehicle speed, 4 wheel speeds, Steering wheel angle | ✅ Yes: gt: Ego lateral velocity |
| `β` (sideslip angle) | Angle between where the car points and where it moves | Same as `vy` | ✅ Yes, derived: atan(gt: Ego lateral velocity / gt: Ego forward velocity) |
| `φ_b` (road bank) | Sideways tilt of the road (not the car's own roll) | Lateral acceleration raw, Yaw rate raw, Vehicle speed | 🟡 Approximate: gt: Ego roll includes both bank and body roll |
| `θ_g` (road grade) | Uphill / downhill slope of the road (not the car's own pitch) | Longitudinal acceleration raw, 4 wheel speeds, Vehicle speed, Road slope | 🟡 Approximate: gt: Ego pitch includes both grade and body pitch (Road slope is only an ECU estimate) |
| `b_r` (yaw-rate bias) | Constant offset of the yaw-rate sensor | Yaw rate raw, Standstill, Vehicle speed, Steering wheel angle | ✅ Yes, derived: Yaw rate raw − gt: Ego yaw rate |
| `b_ax` (`a_x` bias) | Constant offset of the forward acceleration sensor | Longitudinal acceleration raw, Standstill, 4 wheel speeds | 🟡 Derived: Longitudinal acceleration raw − gt: Ego forward acceleration (need to know whether gt includes gravity) |
| `b_ay` (`a_y` bias) | Constant offset of the sideways acceleration sensor | Lateral acceleration raw, Standstill, Yaw rate raw, Vehicle speed | 🟡 Derived: Lateral acceleration raw − gt: Ego lateral acceleration (same gravity caveat) |

### (c) Slow parameter adaptation (online)

| Parameter to estimate | Meaning | Signals usable to estimate it | In ground truth? |
| --- | --- | --- | --- |
| `Cf` (front cornering stiffness) | Current front tyre grip (wear, temperature, road) | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed, plus the states from (b) | ❌ No |
| `Cr` (rear cornering stiffness) | Current rear tyre grip | Same as `Cf` | ❌ No |
| `m` (mass, changes with passengers) | Current weight, including passengers and load | Front motor torque, Front motor speed, wheel angular speeds, Friction brake torque all wheels, Master cylinder pressure, Longitudinal acceleration raw, Road slope | ❌ No |
| `K_us` (understeer gradient) | How much extra steering the car needs as cornering gets harder | Steering wheel angle, Lateral acceleration raw, Vehicle speed | ❌ No |
| Excitation gate (is the data informative enough to update?) | On / off switch: is the driving rich enough to learn from? | Lateral acceleration raw, Yaw rate raw, Steering wheel angle, Steering wheel speed, Vehicle speed | ❌ No (not a quantity to measure) |

### (d) EPS model and identification

| Parameter to estimate | Meaning | Signals usable to estimate it | In ground truth? |
| --- | --- | --- | --- |
| `J_c` (column inertia) | How hard the steering column is to spin up | Steering wheel angle, Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `B_c` (column damping) | Resistance that grows with steering speed | Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `T_fric` (Coulomb / Stribeck friction) | Fixed torque needed to start the column moving | Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `k_tb` (torsion bar stiffness) | How stiff the twist bar between wheel and motor is | Steering torque, Steering wheel angle, Steering motor torque | ❌ No |
| Assist map | How much help the motor adds for a given driver torque and speed | Steering motor torque, Steering torque, Vehicle speed | ❌ No |
| `T_aligning` (tyre aligning torque) | Torque from the tyres that pushes the wheel back to centre | Steering torque, Steering motor torque, Lateral acceleration raw, Steering wheel angle, Vehicle speed | ❌ No |
| `τ_d` (actuator latency) | Delay from command to first steering movement | Steering motor torque, Steering wheel angle (the controller's torque/angle request is missing) | ❌ No (gt: Steering robot command → robot angle only gives the robot's latency) |
| `f_bw` (actuator bandwidth) | Fastest steering command the EPS can still follow, in Hz | Steering motor torque, Steering wheel angle (sine sweep) | ❌ No |
| `δ_rate` (rate limit) | Fastest the steering angle can change, in °/s | Steering wheel speed, Steering motor torque | ❌ No |

### (e) Driver model and driver torque

The PRD keeps the driver model (preview, steering gain, `τ_arm`, `k_arm`, `B_arm`) simulation only: its values come from the simulator config. The rows below list what could identify it from logs.

| Parameter to estimate | Meaning | Signals usable to estimate it | In ground truth? |
| --- | --- | --- | --- |
| `T_driver` (driver torque) | Torque the driver puts on the steering wheel | Steering torque, Steering motor torque, Steering wheel angle, Steering wheel speed, Lateral acceleration raw, Vehicle speed | ❌ No (Driver steering torque is in `ego`, but it is an ECU estimate, not ground truth) |
| Hands-on / override state | Is the driver holding / overriding the wheel? | Same as `T_driver` | ❌ No |
| Preview time / distance (driver model) | How far ahead the driver looks | gt: Ego X position, gt: Ego Y position, gt: Ego yaw, Steering wheel angle, Vehicle speed | ❌ No |
| Steering gain (driver model) | How strongly the driver steers for a given path error | Same as preview time | ❌ No |
| `τ_arm` (reaction delay) | Driver's reaction delay | Steering wheel angle, Steering torque, gt: Ego Y position, gt: Ego yaw | ❌ No |
| `k_arm`, `B_arm` (arm stiffness, arm damping) | How stiff / damped the driver's arms are on the wheel | Steering torque, Steering wheel angle, Steering wheel speed, Steering motor torque | ❌ No |

---

## 2. CSV signal to internal symbol

Internal values are SI (angles in rad). The UI displays degrees. `—` = no symbol in the docs, only a code column.

### `ego` signals

| CSV signal | Internal symbol | Code column | Unit in CSV | Conversion | Rate (Hz) | Resampling |
| --- | --- | --- | --- | --- | --- | --- |
| Vehicle speed | `v` | `v` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front left wheel speed | `v_fl` | `v_fl` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front right wheel speed | `v_fr` | `v_fr` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Rear left wheel speed | `v_rl` | `v_rl` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Rear right wheel speed | `v_rr` | `v_rr` | km/h | ÷ 3.6 → m/s | 50 | Linear |
| Front left wheel angular speed | `ω_fl` | `w_fl` | rad/s | None | 50 | Linear |
| Front right wheel angular speed | `ω_fr` | `w_fr` | rad/s | None | 50 | Linear |
| Rear left wheel angular speed | `ω_rl` | `w_rl` | rad/s | None | 50 | Linear |
| Rear right wheel angular speed | `ω_rr` | `w_rr` | rad/s | None | 50 | Linear |
| Front motor speed | `ω_m` | `w_m` | rpm | × 2π/60 → rad/s | 100 | Linear |
| Odometer | — | `odo` | cm | ÷ 100 → m | 50 | Linear |
| Front left wheel rotation counter | — | `n_fl` | count | None | 50 | Hold |
| Front right wheel rotation counter | — | `n_fr` | count | None | 50 | Hold |
| Rear left wheel rotation counter | — | `n_rl` | count | None | 50 | Hold |
| Rear right wheel rotation counter | — | `n_rr` | count | None | 50 | Hold |
| Front left wheel direction | — | `dir_fl` | state | None | 50 | Hold |
| Front right wheel direction | — | `dir_fr` | state | None | 50 | Hold |
| Rear left wheel direction | — | `dir_rl` | state | None | 50 | Hold |
| Rear right wheel direction | — | `dir_rr` | state | None | 50 | Hold |
| Standstill | `standstill` | `standstill` | flag | None | 50 | Hold |
| Longitudinal acceleration, raw | `a_x` | `a_x` | m/s2 | None | 100 | Linear |
| Longitudinal acceleration, filtered | — | `a_x_filt` | m/s2 | None | 100 | Linear |
| Lateral acceleration, raw | `a_y` | `a_y` | m/s2 | None | 100 | Linear |
| Lateral acceleration, filtered | — | `a_y_filt` | m/s2 | None | 100 | Linear |
| Yaw rate, raw | `r` | `r` | deg/s | × π/180 → rad/s | 100 | Linear |
| Yaw rate, filtered | — | `r_filt` | deg/s | × π/180 → rad/s | 100 | Linear |
| Road slope | `θ_ECU` | `theta_ecu` | % | atan(x / 100) → rad | 50 | Linear |
| Steering wheel angle | `δ_sw` | `delta_sw` | deg | × π/180 → rad | 100 | Linear |
| Steering wheel speed | `δ̇_sw` | `delta_sw_dot` | deg/s | × π/180 → rad/s | 100 | Linear |
| Steering torque | `T_sens` | `T_sens` | Nm | None | 100 | Linear |
| Driver steering torque | `T_driver,ECU` | `T_driver_ecu` | Nm | None | 50 | Linear |
| Steering motor torque | `T_EPS` | `T_EPS` | Nm | None | 50 | Linear |
| Accelerator pedal position | — | `pedal_acc` | % | None | 100 | Linear |
| Brake pedal position | — | `pedal_brk` | % | None | 50 | Linear |
| Brake pedal travel | — | `pedal_brk_travel` | mm | None | 50 | Linear |
| Front motor torque | `T_m` | `T_m` | Nm | None | 100 | Linear |
| Friction brake torque, all wheels | `T_brk` | `T_brk` | Nm | None | 25 | Linear |
| Master cylinder pressure | `p_mc` | `p_mc` | bar | None | 50 | Linear |
| Front left wheel brake pressure, estimated | — | `p_fl` | bar | None | 50 | Linear |
| Front right wheel brake pressure, estimated | — | `p_fr` | bar | None | 50 | Linear |
| Rear left wheel brake pressure, estimated | — | `p_rl` | bar | None | 50 | Linear |
| Rear right wheel brake pressure, estimated | — | `p_rr` | bar | None | 50 | Linear |

### `gt` signals

| CSV signal | Internal symbol | Code column | Unit in CSV | Conversion | Rate (Hz) | Resampling |
| --- | --- | --- | --- | --- | --- | --- |
| Ego X position | — | `gt_x` | m | None | 100 | Linear |
| Ego Y position | — | `gt_y` | m | None | 100 | Linear |
| Ego speed | — | `gt_v` | m/s | None | 100 | Linear |
| Ego forward velocity | `v_x,gt` | `gt_vx` | m/s | None | 100 | Linear |
| Ego lateral velocity | `v_y,gt` | `gt_vy` | m/s | None | 100 | Linear |
| Ego vertical velocity | — | `gt_vz` | m/s | None | 100 | Linear |
| Ego lateral speed relative to the line | — | `gt_vy_line` | m/s | None | 100 | Linear |
| Ego forward acceleration | `a_x,gt` | `gt_ax` | m/s2 | None | 100 | Linear |
| Ego lateral acceleration | `a_y,gt` | `gt_ay` | m/s2 | None | 100 | Linear |
| Ego vertical acceleration | — | `gt_az` | m/s2 | None | 100 | Linear |
| Ego roll | `φ_gt` | `gt_roll` | deg | × π/180 → rad | 100 | Linear |
| Ego pitch | `θ_gt` | `gt_pitch` | deg | × π/180 → rad | 100 | Linear |
| Ego yaw | `ψ_gt` | `gt_yaw` | deg | × π/180 → rad | 100 | Unwrap, linear |
| Ego roll rate | — | `gt_roll_rate` | deg/s | × π/180 → rad/s | 100 | Linear |
| Ego yaw rate | `r_gt` | `gt_yaw_rate` | deg/s | × π/180 → rad/s | 100 | Linear |
| Steering robot command | `δ_robot,cmd` | `gt_robot_cmd` | deg | × π/180 → rad | 100 | Linear |
| Steering robot angle | `δ_robot` | `gt_robot_angle` | deg | × π/180 → rad | 100 | Linear |
| Steering robot speed | — | `gt_robot_speed` | deg/s | × π/180 → rad/s | 100 | Linear |
| Steering robot acceleration | — | `gt_robot_accel` | deg/s2 | × π/180 → rad/s² | 100 | Linear |

### Out of scope, dropped on load

Lateral distance to target, Lateral speed relative to target, Longitudinal distance to target, Longitudinal speed relative to target, Target X position, Target Y position, Target acceleration, Target speed, Target yaw, Target yaw rate, Time to collision.

### Notes

- **Steering wheel angle** is the handwheel angle `δ_sw`. Road-wheel angle: `δ = δ_sw / i_s`.
- **`a_x`, `a_y`, `r`** are the raw signals. Filtered versions have unknown delay, so estimators skip them.
- **Steering motor torque** is `T_EPS`. Motor side or column side is unknown (open question).
- **`T_aligning`** has no signal. It is computed.

### Not in the list

| Symbol | Status |
| --- | --- |
| `c0`, `c1` (camera) | Optional. Kept if a log has them |
| `T_req` (controller request) | Optional. Kept if a log has it |
| `T_driver_ref`, `hands_on_ref` | Simulator only |

---

## 3. Reference columns

| Column | Derived from | Tier | Caveat |
| --- | --- | --- | --- |
| `vy_ref` | `gt_vy` | Direct | Measurement point and sign to confirm |
| `beta_ref` | `atan(gt_vy / gt_vx)` | Direct | `NaN` when \|`gt_vx`\| < 1 m/s |
| `r_ref` | `gt_yaw_rate` | Direct | |
| `b_r_ref` | `r − gt_yaw_rate` | Direct | Includes any `ego`/`gt` clock offset |
| `bank_ref` | `gt_roll` | Approximate | Bank + body roll |
| `grade_ref` | `gt_pitch` | Approximate | Grade + body pitch |
| `ax_ref` | `gt_ax` | Approximate | Gravity in gt unknown |
| `ay_ref` | `gt_ay` | Approximate | Gravity in gt unknown |
| `b_ax_ref` | `a_x − gt_ax` | Approximate | May contain `g·sin(grade + pitch)` |
| `b_ay_ref` | `a_y − gt_ay` | Approximate | May contain `g·sin(bank + roll)` |

**None on current data:** `T_driver_ref`, `hands_on_ref`, `Cf_m_ref`, `Cr_m_ref`, `K_us_ref`, and all reference parameters (`Cf0`, `Cr0`, `K_us`, `Iz`, `m`, EPS parameters, `eps_latency_ms`).

**Simulator truth:** a file with `t` plus any `_ref` column above, or `T_driver_ref`, `hands_on_ref`, in SI. It replaces the `gt`-derived column and counts as Direct.

### What each tier allows

| Tier | Label in UI | Status |
| --- | --- | --- |
| Direct, or simulator truth | `Reference` | Pass / Fail |
| Approximate | `Approximate reference` | Value only |
| None | `No reference` | Estimate only, reference left empty |

### Output-error validation

Parameters in (a), (c), (d) have no reference on real data. Instead, simulate the model on `ego` inputs and compare its output with `gt`.

| Part | Model output | Compared with | Tier |
| --- | --- | --- | --- |
| (a), (c) | `r` | `gt_yaw_rate` | Reference |
| (a), (c) | `vy` | `gt_vy` | Reference |
| (a), (c) | `a_y` | `gt_ay` | Approximate reference |
| (d) | `δ_sw` | `gt_robot_angle` | Reference, if both share a zero (open question) |

A good fit doesn't prove each parameter: errors can cancel.

---

## 4. ECU baselines

Overlays labelled "ECU baseline, not reference". Never scored.

| Baseline | From | Shown with |
| --- | --- | --- |
| `grade_ecu` | Road slope | `θ_g` in tab (b) |
| `T_driver_ecu` | Driver steering torque | `T_driver` in tab (e) |
