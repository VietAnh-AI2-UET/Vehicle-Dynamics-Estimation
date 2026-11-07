# 2. Only a real reference can pass or fail

## Context

- The real signal list has no direct reference for many outputs (`docs/VDE-PRD-changelog.md`, changes from 0.5).
- Some `gt` signals mix in another effect. `gt_roll` is bank plus body roll, and `gt_pitch` is grade plus body pitch.
- It is unknown whether `gt` acceleration includes gravity, so `ax_ref`, `ay_ref` and their biases are also uncertain.
- A pass or fail against such a signal would claim more than the data supports.

## Decision

- Every reference has a tier (`Tier`, `REF_TIERS` in `vde/log_loader.py`):
  - `Reference`: can show Pass or Fail.
  - `Approximate reference`: shows the value only.
  - `No reference`: shows no value.
- `score()` returns Pass or Fail only for the `Reference` tier.
- A simulator truth column replaces the column derived from `gt` and has the `Reference` tier.
- ECU estimates (`Log.baselines`) are overlays and are never references.

## Consequences

- On current real data, many metrics can never pass or fail, including `φ_b`, `θ_g`, `b_ax` and `b_ay` (PRD section 3). AC-03 can only be confirmed on the simulator (PRD R22).
- Output-error metrics were added as an indirect check. Parameter errors can cancel, so a good fit does not prove each value (PRD R24).
- `test_tiers_match_the_agreed_split` fixes which references are `Reference`. Changing the split means changing that test.
