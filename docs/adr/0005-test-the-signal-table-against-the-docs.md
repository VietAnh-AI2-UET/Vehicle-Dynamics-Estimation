# 5. Test the signal table against the docs

## Context

- The signal table exists in three places:
  - `docs/motion-signal-list.csv`: the signal list.
  - `SIGNALS`, `OUT_OF_SCOPE` and `REF_TIERS` in `vde/log_loader.py`: the code.
  - `docs/signal-mapping.md`: the rules.
- The `vde/log_loader.py` docstring states that tests keep the code and the docs in sync.

## Decision

- `test_signal_table_matches_the_csv_list` requires each signal's source, name, unit and rate in `SIGNALS` to match the CSV.
- `test_every_signal_and_ref_is_documented` requires every signal, reference and out-of-scope name to appear in `signal-mapping.md`.
- The signal table stays hand-written in the code. It is not generated from the CSV.

TODO: confirm rationale for tests over generating the table from the CSV. Neither the code nor the git log says why.

## Consequences

- A signal change must update the CSV, the code and `signal-mapping.md` in one commit.
- Editing Markdown can fail a test. The test matches literal strings such as `` | Vehicle speed | `` and `` `v` ``, so reformatting those tables can break it.
- The test confirms that names appear in `signal-mapping.md`, not that its units or conversions are right. Those columns are still checked by hand.
