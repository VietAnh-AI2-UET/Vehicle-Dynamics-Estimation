# Architecture

Most of the system is still planned. This page separates what exists from what the [PRD](VDE-PRD-ENG.md) specifies, so check the status column before looking for code.

## Repository map

| Path | Contains | Status |
| --- | --- | --- |
| `vde/log_loader.py` | M12 Log Loader, plus the reference tiers and `score()` | Implemented |
| `tests/test_log_loader.py` | Loader tests, including checks that the signal docs match the code | Implemented |
| `docs/motion-signal-list.csv` | Test-vehicle signal list. The tests read this file | Source of truth |
| `docs/signal-mapping.md` | Signal mapping and reference rules. The tests read this file | Source of truth |
| `docs/VDE-PRD-ENG.md` | Requirements, with history in `docs/VDE-PRD-changelog.md` | Draft v0.6 |
| `docs/problem-definition.md` | Problem background and symbols | Reference |
| `docs/roadmap.md` | Plan from 6 Nov to 4 Dec 2026, and module owners | Reference |
| `ui/` | Static mock of the M11 UI (`index.html`, `styles.css`) | Mock |
| `presentation/deck.html` | Kickoff deck | Standalone |

## Modules

IDs come from PRD section 4.2. Only M12 and the M11 mock exist.

| Module | Responsibility | Feature | Status | Location |
| --- | --- | --- | --- | --- |
| M12 Log Loader | Read and preprocess CSV logs | All | Implemented | `vde/log_loader.py` |
| M11 UI | Load files, trigger runs, show results | All | Mock only | `ui/` |
| M10 Simulator Script | Plant model and test-log generator, outside the UI | All | Planned | TODO |
| M1 Offline Identifier | Find the nominal parameter set | (a) | Planned | TODO |
| M2 Bias Removal | Subtract `b_r`, `b_ax`, `b_ay` | (b) | Planned | TODO |
| M3 State Estimator | Estimate `β`, `vy`, `φ_b`, `θ_g`, `T_driver` | (b) | Planned | TODO |
| M4 Sideslip Observer Blend | Blend observers by excitation | (b) | Planned | TODO |
| M5 Excitation Gate | Decide whether slow parameters may update | (c) | Planned | TODO |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m`, output `K_us` | (c) | Planned | TODO |
| M7 EPS Model | Steering column, friction and latency model | (d) | Planned | TODO |
| M8 Driver Model | Simulate the driver | (e) | Planned | TODO |
| M9 Driver Torque Estimator | Estimate `T_driver` and hands-on state | (e) | Planned | TODO |

TODO: confirm where the planned modules will live. The repo does not define a layout for them yet.

TODO: confirm the UI framework. The PRD says Dash, while `docs/roadmap.md` section 7 lists it as a decision due by 11 Nov 2026. Dash is not in `requirements.txt`.

Roadmap milestones are also named M0–M4, and they are unrelated to modules M1–M4.

## Main flow

Solid boxes and arrows exist today. Dashed ones are planned, as specified in PRD section 4.1.

```mermaid
flowchart LR
    SIM["M10 Simulator<br/>(planned)"]:::planned
    VEH["Test vehicle log<br/>(none received yet)"]:::planned
    CSV["CSV log<br/>ego + gt columns"]
    TRUTH["Simulator truth file<br/>(optional)"]
    SIM -.-> CSV
    SIM -.-> TRUTH
    VEH -.-> CSV

    subgraph M12["M12 Log Loader: vde/log_loader.py"]
        STEPS["Rename, convert to SI,<br/>resample to 100 Hz,<br/>split ego / gt, derive refs"]
    end
    CSV --> STEPS
    TRUTH --> STEPS

    STEPS --> EGO["Log.ego"]
    STEPS --> GT["Log.gt, Log.refs"]
    STEPS --> BASE["Log.baselines"]

    OFF["Offline identification<br/>M1, M7 (planned)"]:::planned
    ON["Online estimator, 10 ms<br/>M2-M6, M9 (planned)"]:::planned
    SCORE["Scoring<br/>score() exists, pipeline planned"]:::planned
    UI["M11 UI<br/>(mock only)"]:::planned

    EGO -.-> OFF
    EGO -.-> ON
    OFF -.->|start values, EPS model| ON
    OFF -.-> SCORE
    ON -.-> SCORE
    GT -.-> SCORE
    SCORE -.-> UI
    BASE -.->|labelled overlay, never scored| UI

    classDef planned stroke-dasharray: 5 5
```

## Boundaries

| Rule | Source | Enforced by |
| --- | --- | --- |
| Estimators read `Log.ego` only. `gt` and references are for scoring | PRD 1.4, [ADR 0001](adr/0001-estimators-read-ego-only.md) | `test_ego_never_contains_gt_or_reference_data` checks the frame contents. Nothing stops code from reading `Log.gt`, so this needs review |
| Only a `Reference` tier can pass or fail | PRD section 3, [ADR 0002](adr/0002-only-a-real-reference-can-pass-or-fail.md) | `score()`, `test_only_a_real_reference_can_pass_or_fail` |
| ECU baselines are overlays, never references | PRD FR-U10, `signal-mapping.md` section 5 | `test_baselines_are_kept_apart_from_refs` |
| Code downstream of M12 works in SI on the 100 Hz grid. The UI displays degrees | PRD 4.3, [ADR 0003](adr/0003-resample-logs-to-a-100-hz-si-grid.md) | `test_units_are_converted_to_si`, `test_all_rates_land_on_one_100_hz_grid` |
| Only M12 knows the raw log layout | PRD R9, [ADR 0004](adr/0004-assume-one-wide-csv-per-log.md) | Review |
| The UI does not simulate. M10 reaches it only through files | PRD 4.5.1 | Review, once both exist |
| Simulator true values go only in truth files, never as extra `ego` or `gt` columns | PRD 4.4, FR-S4 | Review, once M10 exists |

`vde/log_loader.py` imports only the standard library, NumPy and pandas. `ui/` has no JavaScript and no link to `vde/`.

## Vocabulary

| Term | Meaning |
| --- | --- |
| Features (a)–(e) | (a) nominal identification, (b) state estimation, (c) slow parameter adaptation, (d) EPS identification, (e) driver |
| `ego` | Production sensor signals, available to estimators |
| `gt` | Ground-truth signals from reference instruments, for scoring only |
| `_ref` column | Scoring reference, derived from `gt` or supplied by a simulator truth file |
| Tier | How far a reference can be trusted: `Reference`, `Approximate reference` or `No reference` |
| Baseline | ECU estimate shown for comparison, never used as a reference |
