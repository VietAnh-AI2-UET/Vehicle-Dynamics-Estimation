# Simulator architecture (M10)

## Open loop (straight, circle, step, sweep, ramp)

A steering robot drives the car.

```mermaid
flowchart LR
    CFG["config.py<br/>read yaml + CSVs"] --> LOOP
    subgraph LOOP["Every 10 ms"]
        SC["scenarios.py<br/>steering + target speed"] --> VE["vehicle.py<br/>move the car one step"]
        DI["disturbance.py<br/>faults active now"] --> VE
        VE <--> TY["tyre.py<br/>tyre forces"]
    end
    LOOP --> EPS["eps.py<br/>motor torque"]
    EPS --> SE["sensors.py<br/>add noise, offsets"]
    SE --> WR["writers.py"]
    LOOP --> WR
    WR --> OUT["data/sim/&lt;scenario&gt;/"]
```

1. Read the config, the car and the fault schedule.
2. Every 10 ms: decide the steering, look up active faults, move the car one step.
3. After the loop: work out the EPS motor torque, then turn the true motion into noisy sensor signals.
4. Write the files.

## Closed loop (`lane_keep`)

A simulated driver steers instead of the robot, on a two-part steering column, with the EPS helping.

```mermaid
flowchart LR
    LA["lane.py"] --> DR["driver.py<br/>looks ahead → hand torque"]
    DR --> CO["column.py<br/>wheel ⇄ torsion bar ⇄ column"]
    EPS["eps.py<br/>assist + lane keeping"] --> CO
    CO --> VE["vehicle.py"]
    VE --> DR
    VE --> EPS
    CO --> EPS
```

## Files

| File | Job |
| --- | --- |
| `run.py` | Main loop |
| `config.py` | The only file reader |
| `scenarios.py` | Driving input per scenario |
| `disturbance.py` | Faults active at each moment |
| `vehicle.py`, `tyre.py` | Car motion and tyre forces |
| `eps.py` | EPS motor torque |
| `closed_loop.py`, `driver.py`, `column.py`, `lane.py` | `lane_keep` loop |
| `sensors.py` | True motion → sensor signals |
| `slow_inputs.py` | Extra files for (c) |
| `writers.py` | The only file writer |

## Rules

- **Conditions in, results out.** We set the car, road and faults. Motion (slide, understeer) comes from the physics, never typed in.
- **Reproducible.** Same config + seed → identical files. Only `sensors.py` uses randomness.
- **Real format.** `ego` and `gt` match the test vehicle exactly. Simulator-only values go in `sim-truth`.
