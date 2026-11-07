# Signal Mapping

How the real test-vehicle signal list (`docs/motion-signal-list.csv`) maps onto parts (a)–(e). The PRD (`VDE-PRD-ENG.md`, v0.6) refers here for names, units and references. `vde/log_loader.py` implements the mapping, and `tests/test_log_loader.py` checks it against the CSV list and this file.

The list has 72 signals: 42 `ego` (production sensors) and 30 `gt` (ground truth instruments). 11 of the `gt` signals describe the target vehicle and are out of scope.

So far this is a list of signals, not a log. The file format below is an assumption until a real log arrives (open question in the PRD).

---

## 1. What each parameter can be estimated from

- "Signals usable" means physically usable. It does not change who estimates what: the decisions stay in the PRD. In particular, `m`, `lf`, `lr`, `i_s` stay measured inputs for (a), and (c) still estimates `Cf/m`, `Cr/m`, not `m`, `Cf`, `Cr`.
- Estimator code reads `ego` columns only. The `gt:` entries in the "Signals usable" columns of (a) `Cf0`, `Cr0` and (e) preview, gain and reaction delay are therefore not used as inputs unless the mentor approves it (open question in the PRD).
- `gt:` marks a ground truth signal. All other names are `ego` signals.

### (a) Nominal parameters (offline, test track)

| Parameter to estimate | Signals usable to estimate it | In ground truth? |
| --- | --- | --- |
| `m` (mass) | Front motor torque, Front motor speed, Front/Rear wheel angular speed, Friction brake torque all wheels, Longitudinal acceleration raw, Road slope | ❌ No |
| `Iz` (yaw inertia) | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed (transient sections: step-steer, sine sweep) | ❌ No |
| `lf`, `lr` (CoG position) | Not enough from signals: lateral data only gives a ratio, axle weighing is needed | ❌ No |
| `Cf0`, `Cr0` (cornering stiffness) | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed (offline, gt: Ego lateral velocity could be added) | ❌ No |
| `i_s` (steering ratio) | Steering wheel angle, Yaw rate raw, Vehicle speed (low-speed circle) | ❌ No |
| `K_us` (understeer gradient) | Steering wheel angle, Lateral acceleration raw, Vehicle speed (ISO 4138 steady-state circle) | ❌ No (can only be cross-checked with gt: Ego lateral acceleration + gt: Steering robot angle) |

### (b) Online states

| Parameter to estimate | Signals usable to estimate it | In ground truth? |
| --- | --- | --- |
| `vy` (lateral velocity) | Lateral acceleration raw, Yaw rate raw, Vehicle speed, 4 wheel speeds, Steering wheel angle | ✅ Yes: gt: Ego lateral velocity |
| `β` (sideslip angle) | Same as `vy` | ✅ Yes, derived: atan(gt: Ego lateral velocity / gt: Ego forward velocity) |
| `φ_b` (road bank) | Lateral acceleration raw, Yaw rate raw, Vehicle speed | 🟡 Approximate: gt: Ego roll includes both bank and body roll |
| `θ_g` (road grade) | Longitudinal acceleration raw, 4 wheel speeds, Vehicle speed, Road slope | 🟡 Approximate: gt: Ego pitch includes both grade and body pitch (Road slope is only an ECU estimate) |
| `b_r` (yaw-rate bias) | Yaw rate raw, Standstill, Vehicle speed, Steering wheel angle | ✅ Yes, derived: Yaw rate raw − gt: Ego yaw rate |
| `b_ax` (`a_x` bias) | Longitudinal acceleration raw, Standstill, 4 wheel speeds | 🟡 Derived: Longitudinal acceleration raw − gt: Ego forward acceleration (need to know whether gt includes gravity) |
| `b_ay` (`a_y` bias) | Lateral acceleration raw, Standstill, Yaw rate raw, Vehicle speed | 🟡 Derived: Lateral acceleration raw − gt: Ego lateral acceleration (same gravity caveat) |

### (c) Slow parameter adaptation (online)

| Parameter to estimate | Signals usable to estimate it | In ground truth? |
| --- | --- | --- |
| `Cf` (front cornering stiffness) | Steering wheel angle, Yaw rate raw, Lateral acceleration raw, Vehicle speed, plus the states from (b) | ❌ No |
| `Cr` (rear cornering stiffness) | Same as `Cf` | ❌ No |
| `m` (mass, changes with passengers) | Front motor torque, Front motor speed, wheel angular speeds, Friction brake torque all wheels, Master cylinder pressure, Longitudinal acceleration raw, Road slope | ❌ No |
| `K_us` (understeer gradient) | Steering wheel angle, Lateral acceleration raw, Vehicle speed | ❌ No |
| Excitation gate (is the data informative enough to update?) | Lateral acceleration raw, Yaw rate raw, Steering wheel angle, Steering wheel speed, Vehicle speed | ❌ No (not a quantity to measure) |

### (d) EPS model and identification

| Parameter to estimate | Signals usable to estimate it | In ground truth? |
| --- | --- | --- |
| `J_c` (column inertia) | Steering wheel angle, Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `B_c` (column damping) | Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `T_fric` (Coulomb / Stribeck friction) | Steering wheel speed, Steering torque, Steering motor torque | ❌ No |
| `k_tb` (torsion bar stiffness) | Steering torque, Steering wheel angle, Steering motor torque | ❌ No |
| Assist map | Steering motor torque, Steering torque, Vehicle speed | ❌ No |
| `T_aligning` (tyre aligning torque) | Steering torque, Steering motor torque, Lateral acceleration raw, Steering wheel angle, Vehicle speed | ❌ No |
| `τ_d` (actuator latency) | Steering motor torque, Steering wheel angle (the controller's torque/angle request is missing) | ❌ No (gt: Steering robot command → robot angle only gives the robot's latency) |
| `f_bw` (actuator bandwidth) | Steering motor torque, Steering wheel angle (sine sweep) | ❌ No |
| `δ_rate` (rate limit) | Steering wheel speed, Steering motor torque | ❌ No |

### (e) Driver model and driver torque

| Parameter to estimate | Signals usable to estimate it | In ground truth? |
| --- | --- | --- |
| `T_driver` (driver torque) | Steering torque, Steering motor torque, Steering wheel angle, Steering wheel speed, Lateral acceleration raw, Vehicle speed | ❌ No (Driver steering torque is in `ego`, but it is an ECU estimate, not ground truth) |
| Hands-on / override state | Same as `T_driver` | ❌ No |
| Preview time / distance (driver model) | gt: Ego X position, gt: Ego Y position, gt: Ego yaw, Steering wheel angle, Vehicle speed | ❌ No |
| Steering gain (driver model) | Same as preview time | ❌ No |
| `τ_arm` (reaction delay) | Steering wheel angle, Steering torque, gt: Ego Y position, gt: Ego yaw | ❌ No |
| `k_arm`, `B_arm` (arm stiffness, arm damping) | Steering torque, Steering wheel angle, Steering wheel speed, Steering motor torque | ❌ No |

---

## 2. CSV signal to internal symbol

Internal values are SI, so angles are in rad. The UI and Section 3 of the PRD display degrees. `—` means the signal has no symbol in the docs yet, only a code column. Resampling is defined in Section 3 below.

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

### Notes on specific signals

- **Steering wheel angle** is the handwheel angle `δ_sw`. The road-wheel angle is `δ = δ_sw / i_s`. The PRD's `δ` examples (28° on the circle) were already handwheel values, so their numbers stay valid.
- **`a_x`, `a_y`, `r` are the raw signals.** The filtered versions have unknown filter delay, so estimators do not read them by default.
- **Steering motor torque** is used as `T_EPS`, which fills the gap in the `T_driver = T_sens − T_EPS − T_aligning` formula. Whether it is reported at the motor or at the column is unknown (open question in the PRD).
- **`T_aligning`** has no signal. It stays a computed value.
- **Road slope, Driver steering torque** are ECU estimates, so they are baselines (Section 5), not references.

### Expected in the PRD before v0.6, not in the list

| Symbol | Status |
| --- | --- |
| `c0`, `c1` (camera lane coefficients) | Not in the list. Optional. The loader keeps them if a log has them |
| `T_req` (controller torque/angle request) | Not in the list. Optional. The loader keeps it if a log has it |
| `T_driver_ref`, `hands_on_ref` | Not in the list. Only simulator data can provide them |

---

## 3. Preprocessing on upload

`load_log` applies these steps, in this order.

1. **File format (assumed).** One wide CSV, a time column `t` in seconds, one column per signal named as above. An `ego: ` or `gt: ` prefix on a column name is accepted. Slower signals may be empty between their samples. Signal names are unique across `ego` and `gt`, so the source comes from the list.
2. **Rename and sort.** Listed signals become code columns. Out-of-scope signals are dropped. Other columns are reported as unknown and ignored.
3. **Convert** to SI using the tables above.
4. **Resample to 100 Hz.**
   - **Linear:** interpolate between source samples. Upsampling a 50 Hz or 25 Hz signal adds no information, so a 50 Hz signal still limits timing resolution to 20 ms.
   - **Hold:** flags, states and counters keep their last value, because interpolation creates states that never existed.
   - **Unwrap, linear:** `gt_yaw` is unwrapped first, so ±180° crossings do not sweep through every heading.
   - **Dropouts:** where the source samples around a grid point are more than 0.2 s apart (5 samples of the slowest signal), the value stays `NaN`. The grid does not extrapolate before the first or after the last sample.
5. **Split.** `Log.ego` is the only estimator input. `Log.gt` and `Log.refs` go to scoring only. `Log.baselines` goes to the overlays.

---

## 4. Reference columns

| Column | Derived from | Tier on real data | Caveat |
| --- | --- | --- | --- |
| `vy_ref` | `gt_vy` | Direct | Measurement point and sign to confirm |
| `beta_ref` | `atan(gt_vy / gt_vx)` | Direct | `NaN` when \|`gt_vx`\| < 1 m/s, because the ratio is noise there |
| `r_ref` | `gt_yaw_rate` | Direct | |
| `b_r_ref` | `r − gt_yaw_rate` | Direct | Includes any time offset between `ego` and `gt` clocks |
| `bank_ref` | `gt_roll` | Approximate | Equals bank + body roll, so it is high in corners |
| `grade_ref` | `gt_pitch` | Approximate | Equals grade + body pitch, so it moves under braking and acceleration |
| `ax_ref` | `gt_ax` | Approximate | Depends on whether gt acceleration includes gravity |
| `ay_ref` | `gt_ay` | Approximate | Same gravity caveat |
| `b_ax_ref` | `a_x − gt_ax` | Approximate | If gt excludes gravity, this also contains `g·sin(grade + pitch)` |
| `b_ay_ref` | `a_y − gt_ay` | Approximate | If gt excludes gravity, this also contains `g·sin(bank + roll)` |

**None on current data:** `T_driver_ref`, `hands_on_ref`, `Cf_m_ref`, `Cr_m_ref`, `K_us_ref`, and every value in a reference parameters file (`Cf0`, `Cr0`, `K_us`, `Iz`, `m`, EPS parameters, `eps_latency_ms`).

The tier belongs to where the value comes from, not to the quantity. Simulator truth is exact, so a simulator `bank_ref` is a full reference, while a `bank_ref` derived from gt roll is approximate. A simulator truth file has `t` plus any `_ref` column above, plus `T_driver_ref`, `hands_on_ref`, all in SI. A truth column replaces the column derived from gt.

### What each tier allows

| Tier | Label in UI | Status |
| --- | --- | --- |
| Direct, or simulator truth | `Reference` | Pass / Fail |
| Approximate | `Approximate reference` | Value shown, never Pass / Fail |
| None | `No reference` | No value, never Pass / Fail |

### Output-error validation

Parameters in (a), (c), (d) have no reference on real data, so they are checked indirectly: simulate the identified model on `ego` inputs and compare its output with a gt signal.

| Part | Model output | Compared with | Tier |
| --- | --- | --- | --- |
| (a), (c) | `r` | `gt_yaw_rate` | Reference |
| (a), (c) | `vy` | `gt_vy` | Reference |
| (a), (c) | `a_y` | `gt_ay` | Approximate reference (gravity caveat) |
| (d) | `δ_sw` | `gt_robot_angle` | Reference, if robot angle and handwheel angle share a zero (open question) |

A good output fit shows the model reproduces the vehicle in these manoeuvres. It does not prove each parameter value, because errors in different parameters can cancel.

---

## 5. ECU baselines

These are overlays labelled "ECU baseline, not reference". They are never scored and do not set any status.

| Baseline | From | Shown with |
| --- | --- | --- |
| `grade_ecu` | Road slope | `θ_g` in tab (b) |
| `T_driver_ecu` | Driver steering torque | `T_driver` in tab (e) |
