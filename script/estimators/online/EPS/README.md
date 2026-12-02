# Online EPS (d)

Answers one question while driving: **how much steering torque for this much cornering?**

| Output | Meaning |
| --- | --- |
| `K_lat` | Lateral acceleration per unit of normalised torque `u = T / t_max`, in m/s² |
| `u_fr` | Friction: extra `u` needed to get the wheel moving |

Feed-forward law to check them: torque = cornering wanted ÷ `K_lat`, plus `u_fr` in the steering direction.

## Run

```bash
# batch prior from ISO logs, then the online fit on a drive
python -m script.estimators.online.EPS \
    --step  <cleaned step csv> --sweep <cleaned sweep csv> --ramp <cleaned ramp csv> \
    --drive <cleaned ego csv> [...]

# later drives: reuse the prior file
python -m script.estimators.online.EPS --prior data/online/eps/online-eps-prior.csv --drive <csv> [...]
```

`t_max` (largest torque per car) is a tuning field: set it with `--config`.

## Ego columns

`t`, `v`, `r`, `delta_sw_dot`, `T_EPS`, `T_sens`; optional `T_req` (preferred torque), `T_driver_ecu` (driver gate), `roll`. Not in the current ego log: `T_req`, `roll`, a hands-on flag.

## Output (`data/online/eps/`)

| File | Content |
| --- | --- |
| `online-eps-trace.csv` | Per sample: `K_lat`, `u_fr`, points per bucket, fitted, accepted |
| `online-eps-summary.csv` | Final values, `K_lat0`, `u_fr0`, time of first fit, warnings |
| `online-eps-points.csv` | Every accepted point (`a_lat`, `u`, bucket), for plotting |
| `online-eps-prior.csv` | Batch `K_lat0`, `u_fr0` and points per ISO log |

## Test

```bash
pytest tests/test_online_eps.py
```
