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
| `step_steer.yaml` | ISO 7401 sudden steer | (a), (d) |
| `sine_sweep.yaml` | ISO 7401 wavy steer, slow to fast | (a), (d) |
| `slow_ramp.yaml` | Slow steering back and forth | (d) |
| `lane_keep.yaml` | Driver + EPS keep a lane (closed loop) | (e) |
| `online-demo/*` | Tyre-grip drop and control cases | (b), (c) |

## Output (`data/sim/<scenario>/`)

| File | What | Who reads it |
| --- | --- | --- |
| `<scenario>-ego.csv` | Car sensors, with noise and offsets | Estimators (the only file they read) |
| `<scenario>-gt.csv` | Reference instruments, clean | Scoring |
| `<scenario>-sim-truth.csv` | The answer key | Scoring (simulator only) |
| `vehicle-measured.csv` | `m`, `lf`, `lr`, `steering_ratio` | Tab (a) input |
| `vehicle-reference.csv` | True values of what (a) and (d) estimate | Scoring |
| `<scenario>-closed-loop.csv` | Driver torque, motor torque, lane offset | Tab (e), `lane_keep` only |
| `vehicle-handwheel.csv` | Steering-wheel calibration | (e), `lane_keep` only |
| `vehicle-nominal.csv`, `road-tilt-observations.csv` | Start values, road tilt | (c), with `--slow-inputs` |

Same config + same seed → identical files.

## Make a new scenario

Add to `script/sim/configs/`:

- `<scenario>.yaml` — how the car is driven
- `<scenario>-disturbance.csv` — faults over time

`vehicle-true.csv` (the car) is shared. Formats: [FILE-FORMATS.md](FILE-FORMATS.md).

## Test

```bash
pytest tests/test_sim.py
```
