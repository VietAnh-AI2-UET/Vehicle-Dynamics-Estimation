# 4-Week Roadmap: Vehicle Dynamics Estimation

**Period:** Fri 6 Nov 2026 to Fri 4 Dec 2026 | **Team:** 2 members | **Source:** [VDE-PRD-ENG.md](./VDE-PRD-ENG.md)

IDs such as `FR-B1`, `AC-03`, `M10`, `R1` refer to PRD version 0.7.

---

## 1. Goal

By 4 Dec, deliver everything in AC-13: a prototype made of a simulator script and a UI that loads its CSV files, covering features (a)–(e), a 1-page problem statement, a comparison table of 3–5 references, a technical proposal with at least 1 rejected alternative, plots, risks, the repo, and a 20-minute presentation.

**Priority rule (R10):** finish all P0 work first, with (b) and (c) ahead of (d) and (e). P1 work starts only after the P0 freeze at the end of Week 3. P2 work is not planned.

---

## 2. Ownership

| | Member A | Member B |
| --- | --- | --- |
| **Focus** | Simulator script, offline identification, driver model, UI and log loading | Online estimation |
| **Modules** | M1 Offline Identifier, M7 EPS Model, M8 Driver Model, M10 Simulator Script, M11 UI, M12 Log Loader | M2 Bias Removal, M3 State Estimator, M4 Observer Blend, M5 Excitation Gate, M6 Slow Param Adapter, M9 Driver Torque Estimator |
| **Features** | (a), (d), (e) simulation version, simulator script, UI | (b), (c), (e) online version |
| **Research** | ISO test procedures, nominal identifiability, tyre model, EPS, driver models | EKF vs UKF, observability, ratio parameterisation of the bicycle model, RLS vs dual KF/MHE |

**Simulator (M10):** a separate script, run outside the UI, with a config file and seed. It writes the CSV files of PRD section 4.4, and fault injection lives there. The UI only loads files.

Each member reviews the other's code and metric results. Shared work: CSV file formats, mentor questions, technical proposal, FR-R1 model recommendation, presentation.

---

## 3. Timeline

| Milestone | Date | Exit criteria |
| --- | --- | --- |
| **M0 UI mock** | Fri 6 Nov | Both members agree on screens and button behaviour |
| **M1 Foundation** | Fri 13 Nov | Simulator script writes a straight and a circle scenario with reference data. EKF skeleton runs on the output. Mentor questions sent |
| **M2 Core estimation** | Fri 20 Nov | All scenarios and faults run. AC-03 and AC-04 pass. (a) produces a nominal set. Tab (b) shows results from loaded files |
| **M3 P0 freeze** | Fri 27 Nov | Features (a)–(e) work end to end in the UI |
| **M4 Delivery** | Fri 4 Dec | All AC-01 to AC-15 are checked and reported. Presentation given |

---

## 4. Weekly Plan

Type: **R** = research, **D** = development.

### Day 0: Fri 6 Nov (UI day)

| Owner | Type | Task | Done when |
| --- | --- | --- | --- |
| A | D | Build static UI mock in `ui/` (HTML/CSS, no backend, no data) | All 5 tabs, sidebars, and Run flows can be clicked through |
| B | R | Read PRD and task notes, then review the mock against FR-U1 to FR-U5 | Gaps are listed and agreed with A |

### Week 1: 9–13 Nov (Foundation)

**Member A**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| R | Study ISO 4138 and ISO 7401 procedures, and what the scenarios must produce | FR-A1, FR-A2 | 1-page note on scenario definitions |
| R | Identifiability of the nominal set: lateral data alone gives only ratios such as `Cf/m`, so the chosen design takes `m`, `lf`, `lr` as measured inputs (scales, axle weighing). Steering ratio `i_s` is measured too (supplier data, turn plates / alignment rig). Write down the reasons, and what `Iz` needs when not measured | FR-A3, FR-A5, R8, R14 | Written analysis, reviewed with the mentor |
| D | Set up repo, config files, fixed seeds, and test layout | NFR Reproducibility | Fresh clone runs one command |
| D | Start M10 simulator script with config + seed: single-track + Pacejka + roll DoF + banked road, with sensor noise and bias | FR-S1, FR-S5, FR-S7, R3, R13 | Straight and circle scenarios write an `ego` log, a `gt` log and a truth file |
| D | Update the UI mock: every sidebar takes an `ego` log plus an optional `gt` log | FR-U2, FR-U8 | Agreed with B |

**Member B**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| R | Literature survey: sideslip and bank estimation, EKF vs UKF | R5 | Draft comparison table with at least 3 references |
| R | Observability analysis: what can and cannot be separated among `φ_b`, `β`, `Cf` error. Include `m` vs `Cf` and the `Iz/m` assumption, which shape AC-07 | FR-B6, R1 | Written analysis with state vector proposal |
| D | M2 bias removal at standstill and straight driving | FR-B3 | Unit test recovers an injected bias |
| D | M3 EKF skeleton: `β`, `vy` on the linear bicycle model at 10 ms | FR-B1 | Runs on CSV from A's simulator script |

**Shared**

| Type | Task | Done when |
| --- | --- | --- |
| D | Freeze the CSV file formats (PRD section 4.4, R13): one `ego` and one optional `gt` log per test, joined on `t`. Freeze module interfaces too. By Tue 10 Nov | Documented in repo |
| R | Send open questions to the mentor: metric thresholds, real logs with reference data, target ECU budget, default hands-on threshold, whether ratio adaptation is acceptable since the brief says "adapt mass" (R9) | Sent by Mon 9 Nov, answers logged |
| R | Confirm UI framework (see Section 7) | Decision recorded by Wed 11 Nov |
| D | Draft 1-page problem statement | Reviewed by both |

### Week 2: 16–20 Nov (Core estimation)

**Member A**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| D | Finish M10: step-steer, sine sweep, EPS hands-off tests, lane change, long straight, mixed drive. Write all files of PRD section 4.4 | FR-S1, FR-S3, FR-S4, FR-S5, FR-S7 | All scenarios run from config + seed, and the same config and seed give identical files |
| D | Fault injection in the simulator script, with injection time, covering every fault in FR-S2 | FR-S2 | Each fault shows up in the written reference data |
| D | M1 nominal identification: `K_us` from circle, model fit from step and sweep, measured `m`, `lf`, `lr`, `i_s` input | FR-A1 to FR-A3, FR-A5 | AC-01 checked on at least 1 vehicle |
| D | M12 Log Loader: column check, join `ego` and `gt` logs on `t`, 10 ms check, `_ref` derivation | FR-U2, FR-A5, AC-14 to AC-17 | A missing required column, or a missing required row in the measured file, blocks the run with an error naming it, and an unknown `_ref` column warns. A missing `gt` log runs with No reference. Loader tests for AC-16, AC-17 pass |
| D | UI loads files written by the simulator script: sidebars, Run, tabs (a) and (b) | FR-U1, FR-U2, FR-U3 | Run draws real plots and error tables |

**Member B**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| D | Extend M3 with `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay` | FR-B2, FR-B3 | AC-03 and AC-04 pass |
| D | Tune against step-steer and lane change | FR-B1 | AC-02 passes |
| D | M5 excitation gate and `a_y_corr`, `r_corr` | FR-C1, FR-C4 | Gate opens and closes at the FR-C1 defaults (`a_y_corr > 1 m/s²`, `v > 8 m/s`) |
| R | Survey RLS with forgetting, dual KF, MHE, and choose the alternative to compare | FR-C6 | Short note with selection reason |
| D | Start M6 RLS for `Cf/m`, `Cr/m` | FR-C2 | First update loop runs when the gate is open |

**Handoff:** A delivers simulator script files for every fault by Wed 18 Nov, so B can test (b) and (c) against it.

### Week 3: 23–27 Nov (Remaining features, P0 freeze)

**Member A**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| R | Column model and friction model choice, driver model choice (start from two-point preview) | FR-D1, FR-E1 | Notes added to the reference table |
| D | M7 EPS model; identify `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate` from step, sine sweep and slow ramp | FR-D1 to FR-D3 | AC-08 passes. Without `T_req`, runs from motor torque → angle (AC-19) |
| D | M8 preview driver + arm model on the same column as the EPS. Simulation only: parameters come from the config | FR-E1, FR-E2 | Driver follows a lane in simulation |
| D | Closed loop in the simulator script: driver + EPS + vehicle, with a simple lane-keeping controller stub, writing the closed-loop result file | UC-06, FR-S6 | AC-10 passes |
| D | UI tabs (c), (d), (e), with shaded gate regions in (c), start values status, the closed-loop view, `gt` output-error panels in (a), (c), (d), and the camera and `T_req` notices | FR-U3, FR-U4, FR-U9, FR-U11, FR-U12 | AC-12, AC-18 (notice), AC-19 (notice), AC-20 pass |

**Member B**

| Type | Task | Refs | Done when |
| --- | --- | --- | --- |
| D | Finish M6: RLS adapts `Cf/m`, `Cr/m`, with freeze when the gate is closed, bounds, reset behaviour | FR-C2, FR-C3, R2 | AC-05 and AC-06 pass. AC-07 passes: after a mass increase, `Cf/m`, `Cr/m` track the new true ratios and `K_us` stays within target |
| D | Implement the chosen alternative (dual KF or MHE) and compare | FR-C6 | Comparison table and rejection reason written |
| D | M9 `T_driver` and hands-on with threshold + hysteresis | FR-E3, FR-E4 | AC-09 passes |
| D | Validity flag and fallback to nominal when the estimator is unreliable | NFR Safety | Flag drops during a forced failure test |
| D | (b) runs without `c0`, `c1`: camera-corrected observer disabled | FR-B4, FR-U11 | AC-18 passes, with A's notice |

**Handoff:** A exposes `T_EPS` and `T_aligning` from the simulator script by Mon 23 Nov. B uses these plant values first, then switches to the identified EPS model when it is ready.

**Friday 27 Nov:** P0 freeze. Any P0 still failing goes to Week 4 and removes P1 work.

### Week 4: 30 Nov – 4 Dec (Validation and delivery)

| Owner | Type | Task | Refs | Done when |
| --- | --- | --- | --- | --- |
| Both | D | Run the full AC checklist and record pass or fail with plots | AC-01 to AC-12, AC-14 to AC-20 | Results table in repo |
| B | D | Profile the estimator, confirm 10 ms cycle, report compute time | AC-11, R5 | Runtime in report |
| B | D | P1 if time allows: observer blend, camera cross-check, σ output | FR-B4, FR-B5, FR-C5 | Merged by Wed |
| A | D | P1 if time allows: fit quality, `i_s` consistency check, plot and table export, threshold inputs | FR-A4, FR-A6, FR-U6, FR-U5 | Merged by Wed |
| A | D | README for the UI and the simulator script, one-command run, clean-machine test | NFR Usability | Works from a fresh clone |
| B | R | Finalise reference table and traceability of each technique | AC-13 | 3–5 references compared |
| Both | R | Technical proposal, rejected alternative, risks, model recommendation for L2 | FR-R1, AC-13 | Reviewed by Wed |
| Both | D | Code freeze Wed 2 Dec, slides Thu 3 Dec, rehearse 20-minute talk | AC-13 | Rehearsed at least twice |
| Both | D | Final demo Fri 4 Dec | M4 | Delivered |

---

## 5. Requirement Coverage

| Feature | Owner | Developed in | Acceptance |
| --- | --- | --- | --- |
| (a) Nominal | A | Week 2 | AC-01, AC-15 |
| (b) State | B | Weeks 1–2 | AC-02, AC-03, AC-04, AC-18 |
| (c) Slow params | B | Weeks 2–3 | AC-05, AC-06, AC-07 |
| (d) EPS | A | Week 3 | AC-08, AC-19 |
| (e) Driver | A (simulation), B (online) | Week 3 | AC-09, AC-10 |
| Simulator script | A | Weeks 1–2, closed loop in Week 3 | Used by all ACs |
| UI and log loader | A | Day 0, Weeks 1–3 | AC-12, AC-14, AC-16, AC-17, AC-20 |
| Runtime | B | Week 4 | AC-11 |
| Deliverables | Both | Weeks 1, 4 | AC-13 |

---

## 6. Schedule Risks and Fallbacks

| Risk | Early sign | Fallback |
| --- | --- | --- |
| Simulator script is late, and blocks everyone, since the UI has no data without it (A, R13) | No circle scenario by Thu 12 Nov | Drop roll DoF until Week 2. Keep the frozen CSV file formats |
| `m`, `lf`, `lr` not identifiable from lateral data alone (R14) | None: already handled in the design | Not a fallback: they are measured inputs from scales and axle weighing, not scored (FR-A5) |
| `φ_b`, `β`, `Cf` cannot be separated (R1) | AC-03 failing by Wed 18 Nov | Tighter priors on `φ_b`. Confirm AC-03 on simulator data only; real data has no camera `c0`, `c1` (PRD R18) and only an approximate bank reference (R22) |
| `m` and `Cf` cannot be separated online (R1, R14, R17) | None: already handled in the design | Not a fallback: (c) adapts `Cf/m`, `Cr/m` and does not estimate `m`. Mentor confirmation is in the questions due Mon 9 Nov |
| Week 3 overloaded for A | EPS not passing by Wed 25 Nov | Reduce (d) to a 1-mass model with Coulomb friction, and simplify the driver to one-point preview |
| Thresholds or logs unanswered (R9) | No reply by Mon 16 Nov | Use PRD Section 3 values and synthetic data, and state this in the report |
| P0 not done at freeze | Any red AC on 27 Nov | Skip all P1 work. Use Week 4 for P0 only |

---

## 7. Assumptions and Decisions Needed

- Both members work about full time for the whole period. Reduce Week 3 scope first if not.
- **Member names:** replace "Member A" and "Member B". A is whoever owns the UI.
- **UI framework (by Wed 11 Nov):** PRD 0.7 proposes Dash, and `ui/` is a static reference. Dash can load `ui/styles.css` from its `assets/` folder, and its layout maps closely to the mock's HTML.
- **Dates:** Fri 4 Dec is treated as the demo date. Move Week 4 if the actual presentation date differs.
