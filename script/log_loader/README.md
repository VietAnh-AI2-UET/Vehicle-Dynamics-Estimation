# Log Loader (M12)

Cleans raw logs so every other module reads the same thing: short code names, SI units, one 100 Hz clock, plus reference columns for scoring.

## Run

```bash
python -m script.log_loader \
    --ego   data/sim/circle/circle-ego.csv \
    --gt    data/sim/circle/circle-gt.csv \
    --truth data/sim/circle/circle-sim-truth.csv \
    --for   a
```

- `--ego` is required. `--gt` and `--truth` are optional.
- `--for a` (or `b`, `c`, `d`, `e`) checks the log has every column that feature needs.
- Output goes to `data/clean/`. The UI calls the same code in memory.

## Rules

- Estimators read only the cleaned `ego`. Never `gt`, never references.
- No `gt` and no truth → no references → UI shows "No reference".
- Truth beats `gt`: a truth column replaces the one made from `gt`.
- Signal names and units: [signal-mapping.md](../../docs/signal-mapping.md).

## Test

```bash
pytest tests/test_log_loader.py
```
