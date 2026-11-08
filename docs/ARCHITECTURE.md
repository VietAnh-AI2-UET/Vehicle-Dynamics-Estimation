# Architecture

No application code exists yet. This page separates what exists from what the [PRD](VDE-PRD-ENG.md) specifies.

## Repository map

| Path | Contains | Status |
| --- | --- | --- |
| `docs/motion-signal-list.csv` | Test-vehicle signal list | Source of truth |
| `docs/signal-mapping.md` | Signal mapping and reference rules | Source of truth |
| `docs/VDE-PRD-ENG.md` | Requirements, with history in `docs/VDE-PRD-changelog.md` | Draft v0.6 |
| `docs/roadmap.md` | Plan from 6 Nov to 4 Dec 2026, and module owners | Reference |
| `ui/` | Static mock of the M11 UI (`index.html`, `styles.css`) | Mock |
| `presentation/slideshow.html` | Project presentation | Standalone |

## Modules

IDs come from PRD section 4.2. Only the M11 mock exists.

| Module | Responsibility | Feature | Status |
| --- | --- | --- | --- |
| M11 UI | Load files, trigger runs, show results | All | Mock only, in `ui/` |
| M12 Log Loader | Read and preprocess the `ego` and `gt` CSV logs, join them on `t` | All | Planned |
| M10 Simulator Script | Plant model and test-log generator, outside the UI | All | Planned |
| M1 Offline Identifier | Find the nominal parameter set | (a) | Planned |
| M2 Bias Removal | Step 0: initial `b_r`, `b_ax`, `b_ay`, then subtract them | Step 0 | Planned |
| M3 State Estimator | Estimate `β`, `vy`, `φ_b`, `θ_g`; track `b_r`, `b_ax`, `b_ay` | (b) | Planned |
| M4 Sideslip Observer Blend | Blend observers by excitation | (b) | Planned |
| M5 Excitation Gate | Decide whether slow parameters may update | (c) | Planned |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m`, output `K_us` | (c) | Planned |
| M7 EPS Model | Steering column, friction and latency model | (d) | Planned |
| M8 Driver Model | Simulate the driver, inside M10. Simulation only, not identified from logs | (e) | Planned |
| M9 Driver Torque Estimator | Estimate `T_driver` and hands-on state | (e) | Planned |

- **Earlier M12 code:** a first version was removed and stays in git history: `git show 3ea7bde:vde/log_loader.py`, with tests in `tests/test_log_loader.py` at the same commit.
- **UI mock age:** the mock predates PRD 0.6 and the real signal list, so its column hints use earlier names, and it expects one log instead of separate `ego` and `gt` logs.
- **Naming clash:** roadmap milestones are also named M0–M4, and they are unrelated to modules M1–M4.

## Planned flow

Nothing in this flow is implemented. It follows PRD section 4.1, which has the full estimator detail.

```mermaid
flowchart LR
    SIM["M10 Simulator<br/>+ M8 driver model"]
    VEH["Test vehicle log<br/>(none received yet)"]
    EGO["CSV signal log ego"]
    GT["CSV signal log gt<br/>(optional)"]
    TRUTH["Simulator truth file<br/>(optional)"]
    SIM --> EGO
    SIM --> GT
    SIM --> TRUTH
    VEH --> EGO
    VEH --> GT

    M12E["M12 Log Loader<br/>rename, convert to SI,<br/>resample to 100 Hz"]
    M12G["M12 Log Loader<br/>rename, convert to SI,<br/>resample to 100 Hz,<br/>derive refs"]
    EGO --> M12E
    GT --> M12G
    TRUTH --> M12G

    OFF["Offline identification<br/>M1, M7"]
    ON["Online estimator, 10 ms<br/>0: M2 bias removal<br/>(b): M3, M4<br/>(c): M5, M6<br/>(e): M9 T_driver, hands-on"]
    SCORE["Scoring<br/>estimate vs gt-derived ref;<br/>no ref: estimate only"]
    UI["M11 UI"]

    M12E --> OFF
    M12E --> ON
    OFF -->|start values, EPS model| ON
    M12G -->|refs| SCORE
    OFF -->|estimates| SCORE
    ON -->|estimates| SCORE
    SCORE --> UI
    M12E -->|ECU baselines, never scored| UI
```

## Vocabulary

| Term | Meaning |
| --- | --- |
| Features (a)–(e) | (a) nominal identification, (b) state estimation, (c) slow parameter adaptation, (d) EPS identification, (e) driver |
| `ego` | Production sensor signals, available to estimators |
| `gt` | Ground-truth signals from reference instruments, for scoring only |
| `_ref` column | Scoring reference, derived from `gt` or supplied by a simulator truth file |
| Tier | How far a reference can be trusted: `Reference` (pass / fail), `Approximate reference` (value only) or `No reference` (estimate shown, reference empty) |
| Baseline | ECU estimate shown for comparison, never used as a reference |
