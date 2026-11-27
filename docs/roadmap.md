# Roadmap

**6 Nov – 4 Dec 2026 · 2 members · IDs refer to [PRD 0.7](VDE-PRD-ENG.md)**

## Goal

By 4 Dec: a simulator + UI covering features (a)–(e), plus the AC-13 deliverables (problem statement, reference comparison, proposal with a rejected alternative, plots, risks, repo, 20-minute talk).

**Priority:** all P0 first, (b) and (c) before (d) and (e). P1 only after the P0 freeze. No P2.

## Who owns what

| | Member A | Member B |
| --- | --- | --- |
| Focus | Simulator, offline identification, UI, log loading | Online estimation |
| Modules | M1, M7, M8, M10, M11, M12 | M2, M3, M4, M5, M6, M9 |
| Features | (a), (d), (e) simulation side | (b), (c), (e) online side |

Each member reviews the other's code and results. Shared: file formats, mentor questions, proposal, model recommendation, presentation.

## Milestones

| Milestone | Date | Done when |
| --- | --- | --- |
| M0 UI mock | Fri 6 Nov | Screens agreed |
| M1 Foundation | Fri 13 Nov | Simulator writes straight + circle; first estimator runs on it; mentor questions sent |
| M2 Core estimation | Fri 20 Nov | All scenarios and faults run; AC-03, AC-04 pass; (a) works; tab (b) shows results |
| M3 P0 freeze | Fri 27 Nov | (a)–(e) work end to end in the UI |
| M4 Delivery | Fri 4 Dec | All ACs checked; talk given |

## Weekly plan

| Week | Member A | Member B |
| --- | --- | --- |
| Day 0 (6 Nov) | Static UI mock | Review mock against FR-U1–U5 |
| 1 (9–13 Nov) | Study ISO tests; start simulator (straight, circle); repo setup | Literature survey; observability analysis; M2 bias removal; first state estimator |
| 2 (16–20 Nov) | Finish scenarios + faults; (a) nominal; M12 log loader; UI tabs (a), (b) | Extend state estimator (bank, grade, biases); excitation gate; start tyre-grip adapter |
| 3 (23–27 Nov) | (d) EPS; driver model; closed loop; UI tabs (c), (d), (e) | Finish adapter; compare an alternative; driver torque + hands-on; validity flag |
| 4 (30 Nov–4 Dec) | P1 if time; README; clean-machine test | Runtime profiling; P1 if time; reference table |

Week 4, both: run the full AC checklist, write the proposal, code freeze Wed 2 Dec, slides Thu 3 Dec, demo Fri 4 Dec.

**Handoffs:** A delivers fault scenarios by Wed 18 Nov, and steering torques from the simulator by Mon 23 Nov.

## Coverage

| Feature | Owner | Weeks | Acceptance |
| --- | --- | --- | --- |
| (a) Nominal | A | 2 | AC-01, AC-15 |
| (b) State | B | 1–2 | AC-02, AC-03, AC-04, AC-18 |
| (c) Slow | B | 2–3 | AC-05, AC-06, AC-07 |
| (d) EPS | A | 3 | AC-08, AC-19 |
| (e) Driver | A + B | 3 | AC-09, AC-10 |
| Simulator | A | 1–3 | all |
| UI + loader | A | 0–3 | AC-12, AC-14, AC-16, AC-17, AC-20 |
| Runtime | B | 4 | AC-11 |
| Deliverables | Both | 1, 4 | AC-13 |

## Fallbacks

| Risk | Sign | Fallback |
| --- | --- | --- |
| Simulator late (blocks everyone) | No circle by 12 Nov | Drop roll until week 2; keep file formats frozen |
| Bank vs slide can't be separated | AC-03 failing by 18 Nov | Tighter priors; confirm on simulator only |
| Week 3 overloaded for A | EPS failing by 25 Nov | Simpler EPS and driver models |
| No mentor answers | None by 16 Nov | Use PRD targets and synthetic data |
| P0 not done at freeze | Red AC on 27 Nov | Skip all P1 |
