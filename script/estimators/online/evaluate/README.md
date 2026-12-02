# Online evaluation

Scores online (a) and (d) on the simulator scenarios. The only place under `online/` that reads gt, sim truth or reference values, and only after each run.

## Run

```bash
python -m script.estimators.online.evaluate            # data/sim → data/online/
python -m script.estimators.online.evaluate --sim <dir> --out <dir>
```

About 10 s. `data/` is git-ignored, so the numbers are also copied by hand into [RESULTS.md](RESULTS.md).

## Output (`data/online/`)

| File | Content |
| --- | --- |
| `report.md` | Every table below in one page |
| `offline-baseline.csv` | Offline (a) on circle + step + sweep vs truth |
| `nominal-scores.csv` | Online (a) runs: final error, settle time (±5 %), wobble after settling |
| `nominal-excitation.csv` | Each scenario alone: which parameter it can teach |
| `nominal-wrong-prior.csv` | Wrong `Cf0`/`Cr0`: same ratio and different ratio |
| `eps-results.csv` | (d): batch prior, per-log fits, online fits, driver gate, control-law check |
| `nominal-main/`, `eps-drive/`, `eps-closed-loop/` | The modules' own output files for the main runs |
| `nominal-main-trace.png`, `eps-cloud.png`, `eps-trace.png` | Figures |

## Test

```bash
pytest tests/test_online_evaluate.py   # skipped when data/sim is absent
```
