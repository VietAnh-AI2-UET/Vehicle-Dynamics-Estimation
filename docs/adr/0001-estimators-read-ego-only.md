# 1. Estimators read `ego` only

## Context

- Logs mix production sensors (`ego`) with reference instruments (`gt`).
- The goal is to compute unmeasurable quantities using only existing sensors, on a production ECU (PRD 1.2, 1.4).
- An estimator that could read `gt` would score well on data it will not have in production.

## Decision

- `load_log` returns separate frames: `Log.ego` for estimators, `Log.gt` and `Log.refs` for scoring, `Log.baselines` for overlays (`vde/log_loader.py`).
- Each signal's `source` field in `SIGNALS` decides its frame.

## Consequences

- `test_ego_never_contains_gt_or_reference_data` guarantees that `Log.ego` holds no `gt` or `_ref` data.
- All frames sit on one `Log` object, so reading `Log.gt` from an estimator is possible. Only review prevents it.
- Tables in `docs/signal-mapping.md` section 1 list some `gt` signals as physically usable, for (a) and the (e) driver model. Whether offline identification may read `gt` is an open question in the PRD.
