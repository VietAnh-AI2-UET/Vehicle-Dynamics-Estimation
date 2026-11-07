# Architecture

No application code exists yet. This page separates what exists from what the [PRD](VDE-PRD-ENG.md) specifies.

## Repository map

| Path | Contains | Status |
| --- | --- | --- |
| `docs/motion-signal-list.csv` | Test-vehicle signal list | Source of truth |
| `docs/signal-mapping.md` | Signal mapping and reference rules | Source of truth |
| `docs/VDE-PRD-ENG.md` | Requirements, with history in `docs/VDE-PRD-changelog.md` | Draft v0.6 |
| `docs/problem-definition.md` | Problem background and symbols | Reference |
| `docs/roadmap.md` | Plan from 6 Nov to 4 Dec 2026, and module owners | Reference |
| `ui/` | Static mock of the M11 UI (`index.html`, `styles.css`) | Mock |
| `presentation/deck.html` | Kickoff deck | Standalone |

## Modules

IDs come from PRD section 4.2. Only the M11 mock exists.

| Module | Responsibility | Feature | Status | Location |
| --- | --- | --- | --- | --- |
| M11 UI | Load files, trigger runs, show results | All | Mock only | `ui/` |
| M12 Log Loader | Read and preprocess CSV logs | All | Planned | TODO |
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

TODO: confirm the UI framework. The PRD says Dash, while `docs/roadmap.md` section 7 lists it as a decision due by 11 Nov 2026.

- **Earlier M12 code:** a first version was removed and stays in git history: `git show 3ea7bde:vde/log_loader.py`, with tests in `tests/test_log_loader.py` at the same commit.
- **UI mock age:** the mock predates PRD 0.6 and the real signal list, so its column hints use earlier names.
- **Naming clash:** roadmap milestones are also named M0–M4, and they are unrelated to modules M1–M4.

## Planned flow

Nothing in this flow is implemented. It follows PRD section 4.1, which has the full estimator detail.

```mermaid
flowchart LR
    SIM["M10 Simulator"]
    VEH["Test vehicle log<br/>(none received yet)"]
    CSV["CSV log<br/>ego + gt columns"]
    TRUTH["Simulator truth file<br/>(optional)"]
    SIM --> CSV
    SIM --> TRUTH
    VEH --> CSV

    M12["M12 Log Loader<br/>rename, convert to SI,<br/>resample to 100 Hz,<br/>split ego / gt, derive refs"]
    CSV --> M12
    TRUTH --> M12

    OFF["Offline identification<br/>M1, M7"]
    ON["Online estimator, 10 ms<br/>M2-M6, M9"]
    SCORE["Scoring"]
    UI["M11 UI"]

    M12 -->|ego only| OFF
    M12 -->|ego only| ON
    OFF -->|start values, EPS model| ON
    M12 -->|gt, refs| SCORE
    OFF --> SCORE
    ON --> SCORE
    SCORE --> UI
    M12 -->|ECU baselines, never scored| UI
```

## Boundaries

These come from the PRD. Nothing enforces them yet, as there is no code.

| Rule | Source |
| --- | --- |
| Estimators read `ego` only. `gt` and references are for scoring | PRD 1.4 |
| Only a `Reference` tier can pass or fail | PRD section 3 |
| ECU baselines are overlays, never references | PRD FR-U10, `signal-mapping.md` section 5 |
| Code downstream of M12 works in SI on the 100 Hz grid. The UI displays degrees | PRD 4.3 |
| Only M12 knows the raw log layout | PRD R9 |
| The UI does not simulate. M10 reaches it only through files | PRD 4.5.1 |
| Simulator true values go only in truth files, never as extra `ego` or `gt` columns | PRD 4.4, FR-S4 |

## Vocabulary

| Term | Meaning |
| --- | --- |
| Features (a)–(e) | (a) nominal identification, (b) state estimation, (c) slow parameter adaptation, (d) EPS identification, (e) driver |
| `ego` | Production sensor signals, available to estimators |
| `gt` | Ground-truth signals from reference instruments, for scoring only |
| `_ref` column | Scoring reference, derived from `gt` or supplied by a simulator truth file |
| Tier | How far a reference can be trusted: `Reference`, `Approximate reference` or `No reference` |
| Baseline | ECU estimate shown for comparison, never used as a reference |
