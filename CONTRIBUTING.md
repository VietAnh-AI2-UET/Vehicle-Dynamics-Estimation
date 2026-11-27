# Contributing

## Branches

| Branch | Use |
| --- | --- |
| `main` | Stable, default |
| `develop` | Integration |
| `member-A`, `feature/member-b-*` | Personal work branches |

## Commits

Use `type(scope): subject`, for example:

```text
feat(app): set targets for J_c, B_c and k_tb
fix(app): show measured parameters under Reference, not Estimate
docs: shorten module READMEs
```

Add a body for larger changes: what changed and why.

## Pull requests

1. Branch, commit, run `python -m pytest`.
2. Update any doc your change affects. If requirements change, add a line to `docs/VDE-PRD-changelog.md`.
3. Open the PR and ask the other member to review.
4. Mention PRD IDs (`FR-B1`, `AC-03`, …) where they apply.

No linter or formatter is set up yet.
