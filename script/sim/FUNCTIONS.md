# Simulator functions (M10)

Main entry points. Helpers starting with `_` are private. SI inside; only `config.py` and `writers.py` see file units. Tests: `tests/test_sim.py`.

## Call order

```
python -m script.sim
└── run.run
    ├── config.load_inputs
    ├── run.simulate                    open loop, every 10 ms:
    │   ├── scenarios.driver_input
    │   ├── disturbance.conditions_at
    │   ├── vehicle.step
    │   └── eps.fill_hands_off          (after the loop)
    │   or closed_loop.simulate         lane_keep, every 10 ms:
    │   ├── driver.wanted_angle, arm_lag, arm_torque
    │   ├── eps.controller_torque
    │   ├── column.step
    │   └── vehicle.step
    ├── sensors.make_ego
    └── writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `SimConfig` | Everything in the scenario yaml |
| `Vehicle` | The true car from `vehicle-true.csv` |
| `ChangePoint` | One row of the fault schedule |
| `Conditions` | Faults active at one moment |
| `State` | True car state at one moment |

## Key functions

| Function | Does |
| --- | --- |
| `run.run(config_path, out_root)` | One scenario end to end |
| `run.simulate(config, vehicle, change_points)` | Open-loop 10 ms loop |
| `closed_loop.simulate(...)` | `lane_keep` loop |
| `scenarios.driver_input(config, vehicle, state)` | Steering and target speed now |
| `disturbance.conditions_at(change_points, t)` | Faults active at `t` |
| `vehicle.step(...)` | Move the car one step |
| `tyre.lateral_force(...)` | Tyre side force |
| `eps.fill_hands_off(states, vehicle, dt)` | Open-loop motor torque |
| `sensors.make_ego(...)` | True motion → noisy sensor table |
| `writers.write_all(...)` | Write all output files |
