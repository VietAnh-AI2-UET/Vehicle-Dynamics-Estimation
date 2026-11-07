# Contributing

## Code conventions

The repo has no application code yet, and no linter, formatter, type checker or CI configuration.

TODO: confirm the code conventions and whether to adopt a linter and formatter.

## Branches

| Branch | Observed use |
| --- | --- |
| `main` | Default branch on `origin` |
| `develop` | Latest work, ahead of `main` |

No feature branches or merge commits exist in the history, so there is no naming convention to follow yet.

TODO: confirm the feature-branch naming convention.

## Commits

Recent commits use a `type: subject` or `type(scope): subject` prefix. The oldest commits have no prefix.

```text
docs: align docs and UI mock with the real signal list
chore(slide): adjusting slideshow and removed .pdf version
```

- Larger commits add a body explaining what changed and why.

TODO: confirm that `type(scope): subject` is the required format, and which types are allowed.

## Opening a PR

The repo has no PRs so far and no PR template.

1. Branch from `develop`. TODO: confirm the base branch, as the history does not show one.
2. Update the docs your change affects, including the PRD changelog (`docs/VDE-PRD-changelog.md`) if requirements change.
3. Push the branch and open the PR:

   ```bash
   git push -u origin <branch>
   gh pr create --base develop
   ```

4. Ask the other team member to review. `docs/roadmap.md` section 2 says each member reviews the other's code and metric results.

Reference requirement IDs such as `FR-B1` or `AC-03` from the PRD where they apply.
