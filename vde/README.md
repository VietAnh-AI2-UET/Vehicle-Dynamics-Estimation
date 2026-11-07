# `vde`

Python package for the estimation code. It currently holds only the M12 Log Loader.

## Responsible for

- Reading a raw log from a CSV path or a DataFrame.
- Renaming signals, converting to SI and resampling to a 100 Hz grid.
- Splitting the result into `Log.ego`, `Log.gt`, `Log.refs` and `Log.baselines`.
- Deriving `_ref` columns from `gt`, and applying simulator truth over them.
- Assigning reference tiers and turning a metric error into a status with `score()`.
- Reporting required columns a feature lacks (`Log.missing_columns`), reduced-capability notices (`Log.notices`) and unrecognised columns (`Log.unknown_columns`).

## Not responsible for

- Estimation or identification. Modules M1–M9 are not written yet.
- Generating logs. That is M10, the simulator script.
- Displaying results or blocking a run. `missing_columns` only reports, so the caller must act on it.
- Emitting warnings. Unknown columns are only collected in `Log.unknown_columns`.
- Reading measured or reference parameter files (PRD 4.4). The missing-row error in FR-A5 and AC-15 is not implemented.
- Validating the simulator truth file, which must already be in SI.

TODO: confirm whether `score()` and the tiers stay in `log_loader.py` or move when the scoring code is written.

## Start reading

1. `vde/log_loader.py`: the module docstring, then `Log`, then `load_log`.
2. `docs/signal-mapping.md`: the rules this code implements.
3. `tests/test_log_loader.py`: the expected behaviour, one rule per test.

## Dependencies

| Dependency | Used for |
| --- | --- |
| NumPy, pandas | All data handling |
| No other project module | `vde` does not import from `ui/` or `tests/` |

The code does not read `docs/` at runtime, but `tests/test_log_loader.py` requires `SIGNALS`, `OUT_OF_SCOPE` and `REF_TIERS` to stay in step with `docs/motion-signal-list.csv` and `docs/signal-mapping.md`. See [ADR 0005](../docs/adr/0005-test-the-signal-table-against-the-docs.md).
