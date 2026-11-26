# Log Loader, M12

Turns one raw test log (`ego`, optional `gt`, optional simulator truth) into clean files every other module reads: code names, SI units, one 100 Hz grid, plus the `_ref` columns for scoring.

## Run

```bash
python -m script.log_loader \
    --ego   data/sim/circle/circle-ego.csv \
    --gt    data/sim/circle/circle-gt.csv \
    --truth data/sim/circle/circle-sim-truth.csv \
    --for   a
```

- `--ego` is required. `--gt`, `--truth` are optional.
- `--for` checks that the ego log has every column those features need. A missing one stops the run, naming it.
- Outputs go to `data/clean/`. Formats in [FILE-FORMATS.md](FILE-FORMATS.md).

## Rules

- Estimators read `<name>-ego.csv` only. Never `gt`, never refs.
- No `gt` and no truth → no refs. Scoring shows "No reference".
- Truth beats `gt`: a truth column replaces the `gt`-derived one and is tier `Reference`.
- Signal names, units, rates: [docs/signal-mapping.md](../../docs/signal-mapping.md). `signals.py` copies that table.

## Assumed raw format

No real log yet (PRD R9). Assumed: one wide CSV per source, `t` in seconds, column names exactly as in `data/motion-signal-list.csv`, slow signals held or empty between samples. Only this module depends on that.

## Tests

```bash
pytest tests/test_log_loader.py
```

Hand-made raw logs (mixed rates, gaps, unknown columns), plus one full simulator `circle` run loaded end to end.
