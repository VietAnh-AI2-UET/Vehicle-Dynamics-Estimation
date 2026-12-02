# Online (a) Nominal and (d) EPS

Learn the same things as offline (a) and (d), but from normal driving instead of ISO track tests. One 10 ms sample at a time, never looking ahead. Modelled on comma.ai openpilot (`paramsd` for (a), `torqued` for (d)).

| Folder | Learns | Like openpilot |
| --- | --- | --- |
| `nominal/` | Tyre-grip scale `k`, steering ratio `i_s`, steering offset `delta_off` | `paramsd` |
| `EPS/` | `K_lat` (lateral acceleration per unit torque), friction `u_fr` | `torqued` |
| `common/` | Clamp, tuning config, ego reader | — |
| `evaluate/` | Scores both on simulator data | — |

## Run

```bash
# (a): measured file + offline nominal set as prior, then the drive segments in order
python -m script.estimators.online.nominal \
    --measured data/sim/circle/vehicle-measured.csv \
    --nominal-set data/nominal/nominal-set.csv \
    --drive <cleaned ego csv> [<cleaned ego csv> ...]

# (d): batch prior from ISO logs and the online fit in one go
python -m script.estimators.online.EPS \
    --step <cleaned step csv> --sweep <cleaned sweep csv> \
    --drive <cleaned ego csv> [...]

# Score both on data/sim, write tables, report and figures to data/online/
python -m script.estimators.online.evaluate
```

- Logs must be cleaned by the Log Loader first. Only `ego` is read.
- Each `--drive` file is one segment. The motion state restarts per segment; learned values carry over.
- Tuning: `--config tune.json` overrides any field listed in [TUNING.md](TUNING.md).

## Test

```bash
pytest tests/test_online_nominal.py tests/test_online_eps.py tests/test_online_evaluate.py
```

Results on simulator data: [evaluate/RESULTS.md](evaluate/RESULTS.md).
