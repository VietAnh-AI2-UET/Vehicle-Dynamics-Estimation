# Simulator functions (M10)

Every class and function in `script/sim/`. Functions starting with `_` are private to their file. Tests: `tests/test_sim.py`.

Units: everything inside the simulator is SI (rad, rad/s, m/s, m/s²). Only `config.py` sees the file units and only `writers.py` converts back to the real signal units.

## Call order

```
__main__.main
└── run.run
    ├── config.load_inputs            → SimConfig, Vehicle, list[ChangePoint]
    ├── run.simulate                  every dt:
    │   ├── scenarios.driver_input    → DriverInput
    │   ├── disturbance.conditions_at → Conditions
    │   └── vehicle.step              → State   (uses tyre.lateral_force)
    ├── sensors.make_ego              → ego table (SI, internal keys), uses eps.motor_torque
    └── writers.write_all             → 5 csv files
```

## Constants

| Constant | File | Meaning |
|---|---|---|
| `SCENARIO_TYPES`, `NOISE_KEYS` | `config.py` | Accepted scenario types; required `sensors.noise_std` keys |
| `SCENARIO_KEYS`, `OPEN_LOOP_TYPES` | `config.py` | Extra `scenario` keys each type needs; the open-loop types (`step_steer`, `sine_sweep`, `slow_ramp`) |
| `STICK_SPEED` | `eps.py` | Below this steering wheel speed (rad/s) the column is stuck: no friction torque |
| `V_LOW` | `vehicle.py` | Below this speed (m/s) lateral motion is kinematic, no tyre slip |
| `STEER_ROBOT_TAU` | `vehicle.py` | Steering robot lag from command to angle (s) |
| `SPEED_GAIN`, `MAX_MOTOR_TORQUE` | `vehicle.py` | Speed controller gain (1/s) and torque limit (Nm) |
| `ROLL_INERTIA_FACTOR`, `ROLL_DAMPING_RATIO` | `vehicle.py` | Roll inertia as a fraction of `m·(track/2)²`; roll damping ratio |
| `K_RADIUS`, `K_COURSE` | `scenarios.py` | Circle path controller gains |
| `FILTER_CUTOFF_HZ`, `STANDSTILL_SPEED`, `RATE_HZ` | `sensors.py` | Filtered-signal cut-off, standstill threshold, per-signal rate |

## Classes

| Class | File | What it holds |
|---|---|---|
| `ScenarioSettings` | `config.py` | Driving input: scenario type, start and end speed, optional `standstill_s`, plus per-type keys (`radius_m`; `ay_target`, `t_start`, `rate_degs`, `hold_s`; `f_start_hz`, `f_end_hz`; `amplitude_deg`) |
| `SensorSettings` | `config.py` | Noise std per signal, road slope estimate error |
| `OutputSettings` | `config.py` | Optional outputs `camera_c0c1`, `T_req` |
| `SimConfig` | `config.py` | Everything in `<scenario>.yaml`: name, seed, dt, duration + the 3 settings above |
| `Vehicle` | `config.py` | The full true vehicle from `vehicle-true.csv`, incl. EPS column `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d` (no `pacejka_B`: see `tyre.lateral_force`) |
| `ChangePoint` | `config.py` | One row of `<scenario>-disturbance.csv`, file units |
| `Conditions` | `disturbance.py` | Conditions active at one instant, SI units |
| `DriverInput` | `scenarios.py` | Steering wheel command and target speed |
| `State` | `vehicle.py` | True vehicle state at one instant (position, velocities, accelerations, roll, steering, pedal, torque) |

## Functions

### `__main__.py`

| Function | What it does |
|---|---|
| `parse_args(argv)` | Reads the command line: config path and optional output root |
| `main(argv)` | Runs the simulator from the command line, returns the exit code |

### `run.py`

| Function | What it does |
|---|---|
| `run(config_path, out_root)` | Runs one scenario end to end: read, simulate, make ego, write. Returns the written paths |
| `simulate(config, vehicle, change_points)` | The 10 ms loop. Returns the true state and active conditions at every step |

### `config.py`

| Function | What it does |
|---|---|
| `load_inputs(config_path)` | Reads the yaml and finds `vehicle-true.csv` and `<name>-disturbance.csv` next to it |
| `load_config(path)` | Reads `<scenario>.yaml` into a `SimConfig` |
| `load_vehicle(path)` | Reads `vehicle-true.csv` into a `Vehicle` |
| `load_disturbance(path)` | Reads `<scenario>-disturbance.csv` into change points sorted by `t` |
| `_check_open_loop(sc, duration_s, source)` | Open-loop types: speed > 0, `standstill_s <= t_start < duration_s`, `rate_degs > 0`, `amplitude_deg > 0`, `0 < f_start_hz <= f_end_hz` |
| `_require(data, keys, source)` | Raises one error that lists every missing field |

### `disturbance.py`

| Function | What it does |
|---|---|
| `conditions_at(change_points, t)` | Returns the conditions active at `t` (last change point with `point.t <= t`) |
| `_to_si(point)` | Converts one change point from file units to SI |

### `scenarios.py`

| Function | What it does |
|---|---|
| `driver_input(config, vehicle, state)` | Picks the scenario from `config.scenario.type` and returns the driver input |
| `_straight(config, state)` | Zero steering, ramped speed |
| `_circle(config, vehicle, state)` | Path controller that steers to hold the radius, ramped speed |
| `_step_steer(config, vehicle, state)` | ISO 7401 step: 0 until `t_start`, ramp at `rate_degs`, hold `hold_s`, ramp back to 0. Time only |
| `_sine_sweep(config, vehicle, state)` | ISO 7401 sweep: linear chirp `f_start_hz` → `f_end_hz` from `t_start` to `duration_s`, fades in over the first cycle. Time only |
| `_slow_ramp(config, state)` | EPS slow ramp: triangle 0 → +A → −A → 0 at `rate_degs`, repeated from `t_start`. Time only |
| `_steady_state_swa(vehicle, v, ay)` | Steering wheel angle for steady-state `ay`: `i_s · (L + K_us·v²) · a_y / v²` |
| `_target_speed(config, t)` | 0 for `standstill_s`, then a linear ramp from `v_start_kmh` to `v_end_kmh`, in m/s |

### `tyre.py`

| Function | What it does |
|---|---|
| `lateral_force(alpha, normal_load, cornering_stiffness, vehicle, scale)` | Pacejka magic formula. `B = C_α / (C·D·Fz)`, so the slope at zero slip is exactly `scale · C_α` and `Cf`, `Cr` are the true values |

### `vehicle.py`

| Function | What it does |
|---|---|
| `initial_state(config)` | State at t = 0: at the origin, moving at the start speed |
| `step(state, driver, conditions, vehicle, dt)` | Solves bicycle + roll + bank one step forward (RK4); kinematic model below `V_LOW` |
| `_derivatives(s, delta_sw, torque, loads, vehicle, cond)` | Rigid-body derivatives and kinematic `ax`, `ay` |
| `slip_angles(state, vehicle)` | Front and rear axle slip angles |
| `axle_loads(state, vehicle, conditions)` | Front and rear normal loads, with added mass and grade |
| `speed_control(state, driver, vehicle)` | Speed controller: returns accelerator pedal % and motor torque |
| `understeer_gradient(vehicle)` | `K_us = m / L · (lr / Cf − lf / Cr)` |

### `eps.py`

| Function | What it does |
|---|---|
| `motor_torque(delta_sw, vehicle, dt)` | Hands-off `T_EPS`: `J_c·δ̈ + B_c·δ̇ + k_tb·δ + T_fric·sign(δ̇)`, shifted `tau_d` early. Derivatives by `np.gradient` |

### `sensors.py`

| Function | What it does |
|---|---|
| `make_ego(states, conditions, config, vehicle)` | Builds the whole ego table. Creates the seeded random generator |
| `_wheel_signals(states, vehicle, dt)` | Ego #1–5, #11–20: vehicle and wheel speeds, odometer, counters, directions, standstill |
| `_imu_signals(states, conditions, dt)` | Ego #21, #23, #25: raw `a_x`, `a_y`, yaw rate, with bias and gravity leak |
| `_chassis_signals(states, conditions, vehicle, dt)` | Ego #27–42: road slope, steering, hands-off steering torques (driver 0, motor from `eps.motor_torque`), pedals, motor torque, brakes (0) |
| `_add_noise(signals, config, rng)` | Adds Gaussian noise from the yaml to the noisy signals |
| `_derived_signals(ego, vehicle, dt)` | Ego #6–10, #22, #24, #26: wheel angular speeds, motor speed, filtered IMU, made from the noisy signals |
| `_sample_and_hold(signal, dt, rate_hz)` | Updates a signal at 50 or 25 Hz and holds it on the 100 Hz grid |
| `_low_pass(signal, dt, cutoff_hz)` | First-order low-pass for the "filtered" signals |
| `_integrate(signal, dt)` | Cumulative integral (odometer, counters) |
| `_derivative(signal, dt)` | Finite-difference derivative (steering speed) |

### `writers.py`

| Function / constant | What it does |
|---|---|
| `EGO_COLUMNS` | Internal ego key → real column name and unit factor (42 entries) |
| `GT_COLUMNS` | Internal gt key → real column name and unit factor (19 entries) |
| `write_all(out_dir, config, vehicle, states, conditions, ego)` | Builds every table and writes the 5 files |
| `format_ego(ego, states)` | Renames ego signals to the real names and converts units, adds `t` |
| `build_gt(states, conditions, dt)` | Builds the 19-column gt table, no noise |
| `build_sim_truth(states, conditions)` | Builds the sim-truth table: `beta_ref`, `vy_ref`, `bank_ref`, `grade_ref`, `b_r_ref`, `b_ax_ref`, `b_ay_ref` |
| `split_vehicle(vehicle)` | Cuts the true vehicle into measured (`m`, `lf`, `lr`, `steering_ratio`) and reference (`Cf0`, `Cr0`, `Iz`, `K_us`, `J_c`, `B_c`, `k_tb`, `T_fric`, `tau_d`) |
| `_write_table(table, path)` | Writes a time-series csv, quoting names that contain a comma |
| `_write_parameters(params, path)` | Writes a `parameter,value,source` csv |
