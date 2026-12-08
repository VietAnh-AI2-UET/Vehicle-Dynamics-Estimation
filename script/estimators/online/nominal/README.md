# Online nominal (a)

Learns, while driving, three numbers that offline (a) gets from track tests:

| Output | Meaning |
| --- | --- |
| `k` | Tyre-grip scale. Front grip = `k · Cf0`, rear = `k · Cr0` |
| `i_s` | Steering ratio |
| `delta_off` | Steering-angle sensor offset |

Plus `Cf`, `Cr` and `K_us` worked out from them.

## Run

```bash
python -m script.estimators.online.nominal \
    --measured data/sim/circle/vehicle-measured.csv \
    --nominal-set data/nominal/nominal-set.csv \
    --drive seg1-ego.csv seg2-ego.csv
```

| Option | Meaning |
| --- | --- |
| `--measured` | Required. `m`, `lf`, `lr`, `steering_ratio` (start `i_s`), optional `Iz` |
| `--nominal-set` | Offline (a) output: `Cf0`, `Cr0`, and `Iz` if not measured |
| `--Cf0`, `--Cr0` | Stiffness prior by hand, instead of the nominal set |
| `--yaw-bias` | Known gyro offset (e.g. from M2) |
| `--config` | JSON tuning overrides |

`Iz` comes from the measured file, else the nominal set, else a rough guess with a warning.

## Ego columns

`t`, `delta_sw`, `r`, `v`, `a_y`; `T_sens` only for the optional twist correction. Not in the ego log: road roll.

## Output (`data/online/nominal/`)

| File | Content |
| --- | --- |
| `online-nominal-trace.csv` | Per sample: `k`, `i_s`, `delta_off`, `Cf`, `Cr`, their std, gate flags, gyro offset, predicted and measured yaw rate |
| `online-nominal-summary.csv` | Final values, std, prior, settle time, `K_us`, warnings |

## Test

```bash
pytest tests/test_online_nominal.py
```
