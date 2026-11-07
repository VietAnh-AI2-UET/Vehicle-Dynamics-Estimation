# Contributing

Set up and run the tests as described in [README.md](README.md).

## Code conventions

The repo has no linter, formatter, type checker or CI configuration, so nothing checks these automatically. They are patterns observed in `vde/log_loader.py` and `tests/test_log_loader.py`.

TODO: confirm whether to adopt a linter and formatter. The longest existing line is 130 characters, but no limit is defined.

| Topic | Convention | Example |
| --- | --- | --- |
| Names | `snake_case` functions, `UPPER_CASE` constants, leading `_` for private helpers | `load_log`, `MAX_GAP_S`, `_resample` |
| Units in constants | End the name with the unit | `DT_S`, `MIN_VX_FOR_BETA_MPS` |
| Internal units | SI after loading, angles in rad | `delta_sw` |
| Docstrings | Short, on public items and on non-obvious helpers | `_bracketing_gap` |
| Comments | Explain why, not what | The comment on `MAX_GAP_S` |
| Test names | State the behaviour as a sentence | `test_a_dropout_stays_nan_instead_of_being_interpolated` |

## Rules the tests enforce

- Changing a signal means updating `docs/motion-signal-list.csv`, `SIGNALS` in `vde/log_loader.py` and `docs/signal-mapping.md` together.
- Reformatting the tables in `docs/signal-mapping.md` can fail tests, because they match literal strings. See [ADR 0005](docs/adr/0005-test-the-signal-table-against-the-docs.md).
- `Log.ego` must never contain `gt` or `_ref` data. See [ADR 0001](docs/adr/0001-estimators-read-ego-only.md).

## Branches

| Branch | Observed use |
| --- | --- |
| `main` | Default branch on `origin` |
| `develop` | Latest work, currently 3 commits ahead of `main` |

No feature branches or merge commits exist in the history, so there is no naming convention to follow yet.

TODO: confirm the feature-branch naming convention.

## Commits

The last 3 commits on `develop` and the latest on `main` use a `type: subject` prefix. Earlier commits have no prefix.

```text
docs: align docs and UI mock with the real signal list
chore(slide): adjusting slideshow and removed .pdf version
```

- Types seen so far: `docs`, `chore`.
- Subjects are mostly imperative and lowercase after the prefix.
- Larger commits add a body explaining what changed and why.

TODO: confirm that `type(scope): subject` is the required format, and which types are allowed.

## Opening a PR

The repo has no PRs so far and no PR template.

1. Branch from `develop`. TODO: confirm the base branch, as the history does not show one.
2. Run `python -m pytest tests/` and make sure it passes. No CI runs it for you.
3. Update the docs your change affects, including the PRD changelog (`docs/VDE-PRD-changelog.md`) if requirements change.
4. Push the branch and open the PR:

   ```bash
   git push -u origin <branch>
   gh pr create --base develop
   ```

5. Ask the other team member to review. `docs/roadmap.md` section 2 says each member reviews the other's code and metric results.

Reference requirement IDs such as `FR-B1` or `AC-03` from the PRD where they apply.
