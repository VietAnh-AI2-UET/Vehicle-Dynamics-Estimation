# PRD: Vehicle Dynamics Parameter Identification & Online State Estimation

**Version:** 0.7 (draft) | **Part of:** Intern Research Programme – L2/L2+ Lateral Feature, Group 2 | **Product type:** Simulation prototype (Python/MATLAB) + technical proposal for production ECU

**Changelog:** `VDE-PRD-changelog.md` | **Signal names, units, references:** `signal-mapping.md`

---

## 1. Problem Statement

### 1.1 Problem

- Lateral control (LKA/LCA) needs bicycle-model parameters: `m`, `Iz`, `lf`, `lr`, `Cf`, `Cr`, `i_s` (steering ratio).
- About half are not on the datasheet. Some change while driving (`Cf`, `Cr` with tyres/load/road; `m` with passengers).
- No sensor measures `β`, `vy`, `φ_b` (bank), `θ_g` (grade), biases `b_r`, `b_ax`, `b_ay`, or `T_driver`.
- Wrong parameters make lane centering **oscillate or lag**.
- Controller and driver both act on the same steering column, so EPS and driver need models too.

### 1.2 Goal

Compute the unmeasurable quantities **using only existing sensors**: nominal values once per variant, then online adaptation for the vehicle's life.

### 1.3 Inputs / Outputs

|  | Content |
| --- | --- |
| **Production signals (`ego`)** | Steering wheel angle `δ_sw`, Steering wheel speed, Steering torque `T_sens`, Steering motor torque `T_EPS`, Longitudinal acceleration raw `a_x`, Lateral acceleration raw `a_y`, Yaw rate raw `r`, Vehicle speed `v`, 4 wheel speeds, Standstill, Road slope. Driver steering torque as an ECU baseline only |
| **Optional, not in current data** | Camera `c0`, `c1`; controller request `T_req` |
| **Measured parameters (a), required** | `m`, `lf`, `lr` (scales, axle weighing); `i_s` (supplier data, turn plates, alignment rig); optional `Iz`. Inputs, never scored |
| **Reference (scoring only)** | `gt` log, which gives `vy_ref`, `beta_ref`, `r_ref`, `bank_ref`, `grade_ref`, `ax_ref`, `ay_ref` and bias references. Simulator truth files. Not in current data: reference parameters, `T_driver_ref`, `hands_on_ref` |
| **Nominal output (offline)** | `Cf0`, `Cr0`, `K_us`; `Iz` when not measured; EPS parameters |
| **Slow output (online)** | `Cf/m`, `Cr/m`, `K_us` + σ |
| **State output (online, ~10 ms)** | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `T_driver`, hands-on flag |

### 1.4 Constraints

- Estimators read the `ego` log only. The `gt` log and reference data are for scoring only.
- Must run on a production ECU (10 ms cycle, limited compute).
- Update slow parameters only when data is informative (excitation gate).
- The estimator separates `φ_b`/`θ_g` from `a_y`/`a_x` by itself.

### 1.5 Scope

- **In:** parts (a)–(e), simulator script, UI that loads CSV files and shows results, technical docs.
- **Out:** path planning (G1), Euro NCAP (G3), dead reckoning (G4), production code/AUTOSAR, real-vehicle testing, target and time-to-collision signals. Real logs only if the mentor provides them.

---

## 2. User Stories + Use Cases

### 2.1 Personas

- **Controller engineer:** needs `β`, `Cf/m`, `Cr/m` to tune LKA/LCA.
- **Calibration engineer:** runs track tests, needs the nominal set.
- **Function/safety engineer:** needs hands-on/override logic and a confidence flag.
- **Simulation engineer:** needs driver + EPS models, generates test data.

### 2.2 User Stories

| ID | As a… | I want to… | So that… |
| --- | --- | --- | --- |
| US-01 | Calibration engineer | upload ISO 4138/7401 logs and get the nominal set | I don't measure each parameter by hand |
| US-02 | Controller engineer | get `β`, `vy` every 10 ms | the controller compensates sideslip |
| US-03 | Controller engineer | get `φ_b`, `θ_g` separately from `a_y`, `a_x` | a banked road isn't mistaken for a curve |
| US-04 | Controller engineer | have `Cf/m`, `Cr/m` update when data is sufficient | control adapts to tyres and passengers |
| US-05 | Controller engineer | have parameters freeze on straight driving | uninformative data causes no drift |
| US-06 | Controller engineer | know `τ_d`, `f_bw`, `δ_rate` | I don't command beyond the actuator |
| US-07 | Function engineer | know `T_driver` and hands-on state | I can tell the driver from disturbance |
| US-08 | Simulation engineer | run a driver model on the same EPS column | I can tune in closed loop |
| US-09 | Reviewer | see estimate vs reference with pass/fail | I can assess convergence and error quickly |
| US-10 | Simulation engineer | generate logs in the test-vehicle format | the same UI and scoring work on both |

### 2.3 Main Use Cases

**UC-01: Nominal identification (offline)**

- Sidebar A: upload one `ego` log per manoeuvre (Circle ISO 4138, Step-steer and Sine sweep ISO 7401), each with an optional `gt` log, measured parameters, optional reference parameters → Run (a) → nominal set + fit report.
- `m`, `lf`, `lr`, `i_s` come from the measured file and are not scored. `Iz` too if present; otherwise estimated and scored.
- No reference parameters: check by output error (predicted `r`, `vy`, `a_y` vs `gt`).
- Example: `δ_sw=28°`, `a_y=2.0 m/s²`, Vehicle speed `50.4 km/h` (`v=14 m/s`) → `K_us ≈ 2.1 °/g`.

**UC-02: Online state estimation**

- Sidebar O: upload a normal-driving `ego` log and its optional `gt` log; references are derived from `gt` automatically → Run online.
- Every 10 ms: bias removal → EKF/UKF → `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`.
- Example: t=12.00 s, `a_y=0.50` on a 2.9° bank → `φ_b≈2.9°`, `β≈0.1°`.

**UC-03: Slow parameter adaptation**

- Same run as UC-02. Gate opens (`a_y_corr > 1` and `v > 8`) → RLS updates `Cf/m`, `Cr/m` → gate closes → values held.
- Example: t=20–25 s in a curve, `Cf/m` 48.5 → 43.6 N/rad/kg, σ 4.8 → 1.8 N/rad/kg. Unchanged on the highway.

**UC-04: EPS identification (offline)**

- Sidebar D: upload step, sine sweep, slow ramp `ego` logs with optional `gt` logs, optional bench reference parameters → Run (d) → `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate`.
- With `T_req` (hands-off simulator data): `τ_d` is request to steering response.
- Without `T_req` (current robot-driven data): identify from Steering motor torque to Steering wheel angle. `τ_d` covers motor torque to angle only, and the UI shows a notice (R19, R20).

**UC-05: Driver torque and hands-on (online)**

- Same run as UC-02. `T_driver = T_sens − T_EPS − T_aligning`. Above threshold → hands-on = YES.
- Driver steering torque is only an ECU baseline.
- Example: `1.00 − 0.30 − 0.10 = 0.60 Nm` → hands-on.

**UC-06: Closed-loop simulation**

- Simulator runs driver + EPS + vehicle (Pacejka + roll + bank) with injected faults and writes a result file. UI tab (e) plots it.

**UC-07: Test data generation**

- Simulator reads a config (vehicle, scenario, faults with time, noise, seed).
- Writes a separate `ego` and `gt` log per scenario, with real column names, units and rates, plus measured parameters and truth files. Upload works like test-vehicle logs.

---

## 3. Success Metrics

Thresholds are **initial proposals**. Each metric has a reference tier:

| Tier | Source | Status shown |
| --- | --- | --- |
| `Reference` | Direct `gt` signal, or simulator truth | Pass / Fail |
| `Approximate reference` | `gt` signal mixed with another effect | Value only |
| `No reference` | Nothing to compare with | Estimate only, reference left empty |

The last column is the tier on current real data. On simulator data every metric is `Reference`. "Not needed" means the metric uses no external reference.

| Group | Metric | Proposed target | Tier on real data |
| --- | --- | --- | --- |
| Nominal (a) | `m`, `lf`, `lr`, `i_s` | Not applicable (measured input) | Not applicable |
| Nominal (a) | `Iz` error, only when estimated | ≤ 5% | No reference |
| Nominal (a) | `Cf0`, `Cr0`, `K_us` error | ≤ 10% | No reference |
| Nominal (a) | Output error: `r`, `vy` vs `gt` | ≤ 5% of amplitude (new) | Reference |
| Nominal (a) | Output error: `a_y` vs `gt` | ≤ 5% of amplitude (new) | Approximate reference |
| State (b) | `β` RMSE (`a_y` ≤ 4 m/s²) | ≤ 0.3° | Reference |
| State (b) | Steady-state `φ_b` error | ≤ 0.5° | Approximate reference (roll = bank + body roll) |
| State (b) | `θ_g` error | Not set | Approximate reference (pitch = grade + body pitch) |
| State (b) | `b_r` error after convergence | ≤ 0.1 °/s | Reference |
| State (b) | `b_ax`, `b_ay` error after convergence | Not set | Approximate reference (gravity in gt unknown) |
| Slow (c) | `Cf/m`, `Cr/m` error after convergence | ≤ 10% | No reference |
| Slow (c) | Output error, gate open: `r`, `vy` vs `gt` | ≤ 5% of amplitude (new) | Reference |
| Slow (c) | Output error, gate open: `a_y` vs `gt` | ≤ 5% of amplitude (new) | Approximate reference |
| Slow (c) | Convergence time, gate open | ≤ 10 s | Not needed |
| Slow (c) | Drift on long straight (gate closed) | ≈ 0 (unchanged) | Not needed |
| EPS (d) | `τ_d` / `f_bw` error | ≤ 10% | No reference |
| EPS (d) | `k_tb` error | ≤ 5% | No reference |
| EPS (d) | `B_c` error | ≤ 10% | No reference |
| EPS (d) | `J_c` error (seen only at high frequency, trades off with `τ_d`) | ≤ 15% | No reference |
| EPS (d) | Predicted angle vs `gt` Steering robot angle (sine sweep) | ≤ 5% of amplitude | Reference |
| Driver (e) | `T_driver` vs Driver steering torque | Report only | ECU baseline, not a reference |
| Driver (e) | Hands-on detection delay | ≤ 200 ms | No reference |
| Driver (e) | False hands-on rate, hands off | < 1% of the time | No reference |
| System | Compute time per cycle | ≤ 1 ms on target hardware (to be fixed later) | Not needed |
| Deliverable | All 5 features, demo, repo, 20-minute presentation | 100% | Not needed |

Output error is an indirect check: parameter errors can cancel, so a good fit doesn't prove each value (R24).

---

## 4. Technical Architecture

### 4.1 Overall flow

```mermaid
flowchart LR
    subgraph DATA[Data sources]
        SIM["Simulator script M10<br/>scenario, faults, noise, seed<br/>+ driver model M8 (e), simulation only"]
        VEH["Test vehicle<br/>+ reference instruments"]
    end

    FE["CSV signal log ego"]
    FG["CSV signal log gt"]
    DATA --> FE
    DATA --> FG

    PE["M12 Log Loader<br/>rename, convert, 100 Hz"]
    PG["M12 Log Loader<br/>rename, convert, 100 Hz"]
    FE --> PE
    FG --> PG

    subgraph OFF[Offline - once per variant]
        A["(a) Nominal identification"]
        D["(d) EPS identification"]
    end

    subgraph ON[Online estimator - 10 ms]
        B0["0. Bias removal"]
        subgraph BS[b - State params estimation]
            B1["1. Predict: bicycle + roll + EPS"]
            B2["2. Correct: EKF/UKF"]
        end
        subgraph CA[c - Slow params adaptation]
            B3{"3. Excitation gate"}
            B4["4. Adapt Cf/m, Cr/m (RLS forgetting)"]
            B5["5. Freeze params"]
        end
        subgraph DRV[e - Driver torque]
            B6["6. T_driver = T_sens − T_EPS − T_aligning"]
            B7{"7. Hands-on: threshold + hysteresis"}
        end
        B0 --> B1 --> B2 --> B3
        B3 -- yes --> B4
        B3 -- no --> B5
        B4 -.-> B1
        B5 -.-> B1
        B2 -->|states for T_aligning| B6
        B6 --> B7
    end

    PE --> OFF
    PE --> B0
    PE -->|T_sens, T_EPS| B6

    A -->|start values| B1
    D -->|EPS model| B1
    D -->|EPS model| B6
    B2 --> C1["L2 lateral controller<br/>hands-on / override"]
    B4 --> C1
    B7 --> C1

    S["Scoring<br/>estimate vs gt-derived reference;<br/>no gt reference: estimate only"]
    PG -->|refs| S
    OFF -.->|estimates| S
    ON -.->|estimates| S
```

### 4.2 Modules

| Module | Function | Key technique |
| --- | --- | --- |
| M1 Offline Identifier | Find the nominal set | Least squares, frequency-response fit, ISO 4138/7401, measured `m`, `lf`, `lr`, `i_s` fixed |
| M2 Bias Removal | Step 0: initial `b_r`, `b_ax`, `b_ay`, then subtract M3's tracked values | Average during Standstill / steady straight driving |
| M3 State Estimator | `β`, `vy`, `φ_b`, `θ_g`; tracks `b_r`, `b_ax`, `b_ay` as states | EKF/UKF on bicycle + roll |
| M4 Sideslip Observer Blend | Blend observers by excitation | Model-based Kalman + kinematic (`a_y − v·r`); camera correction only with `c0`, `c1` |
| M5 Excitation Gate | Decide whether to update | Thresholds on `a_y_corr`, `v`, information richness |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m`, output `K_us` | RLS with forgetting (compare dual KF / MHE) |
| M7 EPS Model | Column (`J_c`, `B_c`, `k_tb`), `T_fric`, assist map, `τ_d` | 1–2 mass, Coulomb/Stribeck friction |
| M8 Driver Model | Simulate the driver. Simulation only: parameters come from the M10 config, not from logs | Two-point preview + arm (`k_arm`, `B_arm`, `τ_arm`) |
| M9 Driver Torque Estimator | `T_driver`, hands-on | `T_sens − T_EPS − T_aligning` + threshold/hysteresis |
| M10 Simulator Script | Plant and data generator, outside the UI | Bicycle + Pacejka + roll + bank + EPS + driver; fault injection; writes real-format logs, truth and closed-loop files |
| M11 UI | Load files, run (a), (d), online, show results | Per-tab sidebars, plots, output-error panels, tiered tables |
| M12 Log Loader | Read, check, preprocess CSV | Column check, rename, SI, 100 Hz, join `ego` and `gt` logs on `t`, `_ref` derivation |

### 4.3 Models & signals

- **Vehicle:** single-track + roll + bank `φ_b` / grade `θ_g`.
- **Tyre:** Pacejka (plant); linear in `Cf/m`, `Cr/m` (estimator).
- **Interface:** CSV, one row per time record, one column per signal. Raw logs: 25/50/100 Hz, vehicle units. After M12: SI at 100 Hz (10 ms). Parameter files: one row per parameter.
- **Steering angle:** logs carry handwheel angle `δ_sw`. Models use road-wheel angle `δ = δ_sw / i_s`.
- **Stack:** Python (NumPy/SciPy, filterpy or custom), Dash. Keep code easy to port to C.

### 4.4 Data files

Assumed layout, until a real log arrives: per test, one `ego` CSV and one `gt` CSV, each wide with time column `t` in seconds.

| File | Used by | Columns | Required |
| --- | --- | --- | --- |
| Nominal logs (circle, step-steer, sine sweep) | (a) | `t`, Steering wheel angle, Lateral acceleration raw, Yaw rate raw, Vehicle speed | Yes |
| EPS logs (step, sine sweep, slow ramp; robot-driven today) | (d) | `t`, Steering wheel angle, Steering wheel speed, Steering torque, Steering motor torque, Vehicle speed. Optional: `T_req` | Yes |
| Online log | (b)(c)(e) | `t`, Steering wheel angle, Longitudinal acceleration raw, Lateral acceleration raw, Yaw rate raw, Vehicle speed. (e) adds Steering wheel speed, Steering torque, Steering motor torque. Optional: Standstill, 4 wheel speeds, Road slope, Driver steering torque, `c0`, `c1` | Yes |
| `gt` log, one per `ego` log | Scoring | `t` + any `gt` signal | No |
| Measured parameters | (a) | `parameter, value, source`. Rows: `m`, `lf`, `lr`, `steering_ratio`; optional `Iz`. **Not in current data** | Yes |
| Simulator truth signals | (b)(c)(e) | `t` + any of `beta_ref, vy_ref, bank_ref, grade_ref, r_ref, ax_ref, ay_ref, T_driver_ref, hands_on_ref`. **Simulator only** | No |
| Reference parameters | (a), (d), (c) | `parameter, value, source` (e.g. `Cf0`, `Iz`, `eps_latency_ms`; (c): `m` with passengers, `Cf`, `Cr`). **Simulator only** | No |
| Nominal set / EPS parameters (override) | (b)(c)(e) | `parameter, value` | No |
| Closed-loop result | (e) | `t, T_driver_model, T_EPS, lateral_offset` | No |

Rules:
- M12 preprocesses every log first and joins the `ego` and `gt` logs on `t`. Estimators get the `ego` log only; scoring gets the `gt` log.
- Missing `gt` log: the run goes ahead; every row shows the estimate with `No reference`.
- `_ref` columns come from `gt` automatically. Direct: `vy_ref`, `beta_ref`, `r_ref`, `b_r`. Approximate: `bank_ref`, `grade_ref`, `ax_ref`, `ay_ref`, `b_ax`, `b_ay`.
- A simulator truth column replaces the `gt`-derived one and has the `Reference` tier. Bias = `r − r_ref`, `a_x − ax_ref`, `a_y − ay_ref`.
- Missing required column: blocks the run. Unknown column: warning.
- Missing `c0`, `c1`: observer disabled + notice (FR-U11). Missing `T_req`: motor torque → angle + notice (FR-U12). Neither blocks.
- Missing required measured row: error naming the row, Run (a) blocked. An `Iz` row makes `Iz` measured. Measured parameters are never scored.
- (c) reference ratios come from reference parameters. Missing `m` or stiffness: No reference.
- Simulator writes this same format. Its true values go only in truth files, never as extra `ego` or `gt` columns.

### 4.5 UI description

#### 4.5.1 Form

- **Web dashboard** (Dash), running locally.
- **No** simulation in the UI: data comes from uploaded files only.
- **No** 3D or road graphics: time plots show estimate vs reference better.

#### 4.5.2 Usage flow

```mermaid
flowchart LR
    G["Simulator script<br/>or test vehicle"] --> F["CSV files"]
    F --> A["Tab (a): Sidebar A<br/>Run (a)"]
    F --> D["Tab (d): Sidebar D<br/>Run (d)"]
    A -->|nominal start values| O["Tabs (b)(c)(e): Sidebar O<br/>Run online"]
    D -->|EPS parameters| O
    F --> O
```

Run (a) and (d) first. Otherwise Sidebar O uses uploaded override files.

#### 4.5.3 Layout

```
┌──────────────┬──────────────────────────────────────────────┐
│ SIDEBAR      │ [ (a) Nominal | (b) State | (c) Slow |       │
│ (changes     │   (d) EPS | (e) Driver ]                     │
│  with tab)   ├──────────────────────────────────────────────┤
│              │  Plot: estimate / reference / error          │
│ File inputs  │  Panel: output error, predicted vs gt        │
│ Settings     │                                              │
│              │  Table: error, convergence time              │
│ [ Run ]      │    (Reference: Pass / Fail;                  │
│              │     Approximate reference; No reference)     │
└──────────────┴──────────────────────────────────────────────┘
```

#### 4.5.4 Sidebars

| Sidebar | Tabs | Content | Run |
| --- | --- | --- | --- |
| A | (a) | Circle, Step-steer, Sine sweep `ego` logs, each with an optional `gt` log. Measured parameters. Optional reference parameters | (a) only |
| D | (d) | Step, Sine sweep, Slow ramp `ego` logs, each with an optional `gt` log. Optional reference parameters | (d) only |
| O | (b)(c)(e) | `ego` log. Optional `gt` log, truth signals and reference parameters. Start values status (from (a)/(d) or override). Thresholds: gate `a_y_corr`, `v`; hands-on threshold, hysteresis | (b), (c), (e) together |

#### 4.5.5 Content of each tab

| Tab | Displays |
| --- | --- |
| (a) Nominal | 8-row table (`m`, `Iz`, `lf`, `lr`, `Cf0`, `Cr0`, `K_us`, `i_s`): reference / estimate / error %. `a_y` vs `δ` fit for `K_us`. Output error: `r`, `vy`, `a_y` vs `gt`. Measured rows: uploaded value, "Measured, not scored" |
| (b) State | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`: estimate vs reference vs error, with tier. Road slope overlay on `θ_g` ("ECU baseline, not reference"). Camera notice when disabled |
| (c) Slow | `Cf/m`, `Cr/m` (N/rad/kg) with σ, `K_us`; `m` not estimated. Gate regions shaded. Output error, gate open: `r`, `vy`, `a_y` vs `gt` |
| (d) EPS | Output error: predicted angle vs `gt` Steering robot angle (sine sweep). Table: `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate`. `T_req` notice when missing |
| (e) Driver | On-vehicle: `T_driver` estimate, reference if any, Driver steering torque overlay ("ECU baseline, not reference"), hands-on flag, `T_sens`, `T_EPS`, `T_aligning`. Closed-loop: plots from the result file |

#### 4.5.6 Example (AC-03)

1. Simulator: straight road, `φ_b` of 3°, default noise → writes log and truth signals.
2. Tab (b), Sidebar O: upload both → **Run online**.
3. Measured `a_y` ≈ 0.50 m/s², `φ_b` estimate → ≈ 2.9°.
4. Table: `φ_b` error ≤ 0.5° (green) → pass.

On a real log the same row compares with gt roll, so it shows `Approximate reference`, no pass or fail.

---

## 5. Feature Requirements

Priority: **P0** = mandatory, **P1** = should have, **P2** = if time permits.

### (a) Nominal identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-A1 | Read ISO 4138 circle logs; `K_us` from `a_y` vs `δ` (`δ = δ_sw / i_s`) | P0 |
| FR-A2 | Read ISO 7401 step-steer / sine-sweep logs; fit the bicycle model | P0 |
| FR-A3 | Output `Cf0`, `Cr0`, `K_us`, plus `Iz` when not measured | P0 |
| FR-A4 | Report fit quality (residual, uncertainty) | P1 |
| FR-A5 | Upload measured parameters (`m`, `lf`, `lr`, `steering_ratio`; optional `Iz`). Missing row: error naming it, run blocked (AC-15). Rows marked "Measured, not scored" | P0 |
| FR-A6 | Optional, unscored check from a low-speed circle: `δ_sw / i_s ≈ L / R`, `R = v / r`, `L = lf + lr`. Warn above a set tolerance; never changes the measured value | P1 |

### (b) State estimation

| ID | Requirement | P |
| --- | --- | --- |
| FR-B1 | Estimate `β`, `vy` every 10 ms | P0 |
| FR-B2 | Estimate `φ_b`, `θ_g` as slow states | P0 |
| FR-B3 | Estimate `b_r`, `b_ax`, `b_ay`; initialise during Standstill or straight driving | P0 |
| FR-B4 | Blend model-based and kinematic observers by excitation. Camera-corrected observer only with `c0`, `c1` | P1 |
| FR-B5 | Use `c0`, `c1` as a cross-check when present | P1 |
| FR-B6 | Observability analysis: `φ_b` / `β` / `Cf` error; `m` vs `Cf`, `Cr` (only ratios observable). State the `Iz/m` assumption: held at nominal, `Cf/Iz = (Cf/m) / (Iz/m)` | P0 |

### (c) Slow parameter adaptation

**Decision: (c) estimates `Cf/m` and `Cr/m` (N/rad/kg). It does not estimate `m`, `Cf` or `Cr`.**

- Lateral signals show only ratios: `v_y`, `a_y` depend on `Cf/m`, `Cr/m`; yaw on `Cf/Iz`, `Cr/Iz`.
- Example: +300 kg with `Cf`, `Cr` up 18% gives identical `a_y`, `r` (always in steady state; in transients when `Iz` scales with `m`).
- (a) has scales to measure `m`; (c) has none while driving.
- `Iz/m` and `lf`, `lr` held at nominal, so `Cf/Iz = (Cf/m) / (Iz/m)`.
- `K_us = (1/L) · (lr / (Cf/m) − lf / (Cr/m))` needs only the ratios.
- The controller needs only these ratios, so LKA/LCA loses nothing.
- Start values: `Cf0/m`, `Cr0/m` from (a). Limits: R16, R17.

| ID | Requirement | P |
| --- | --- | --- |
| FR-C1 | Excitation gate (default `a_y_corr > 1 m/s²` and `v > 8 m/s`, configurable) | P0 |
| FR-C2 | RLS with forgetting for `Cf/m`, `Cr/m` | P0 |
| FR-C3 | Freeze parameters when the gate is closed | P0 |
| FR-C4 | Compute `a_y_corr`, `r_corr` after subtracting `φ_b`, `b_r`, `b_ay` | P0 |
| FR-C5 | Output σ for `Cf/m`, `Cr/m` | P1 |
| FR-C6 | Compare with at least 1 alternative (dual KF or MHE), document why rejected | P0 |

### (d) EPS model & identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-D1 | 1–2 mass column; identify `J_c`, `B_c`, `k_tb` and Coulomb/Stribeck friction (`T_fric`) | P0 |
| FR-D2 | Identify from step, sine sweep, slow ramp. Input: `T_req` if present (hands off), else Steering motor torque. Output: Steering wheel angle | P0 |
| FR-D3 | Output `τ_d`, `f_bw`, `δ_rate`. Without `T_req`, label `τ_d` as motor torque to angle only | P0 |
| FR-D4 | Compute aligning torque from the tyre model | P1 |
| FR-D5 | Model the assist map | P1 |

### (e) Driver model

| ID | Requirement | P |
| --- | --- | --- |
| FR-E1 | Preview driver (two-point or optimal) in the simulator. Simulation only: parameters set in the M10 config, not identified from logs | P0 |
| FR-E2 | Arm model `k_arm`, `B_arm`, `τ_arm`, on the same column as the EPS | P0 |
| FR-E3 | Online `T_driver = T_sens − T_EPS − T_aligning`. Driver steering torque is not an input | P0 |
| FR-E4 | Hands-on and override detection (threshold + hysteresis) | P0 |
| FR-E5 | Analyse driver impedance effect on the closed loop | P2 |

### Simulator script

| ID | Requirement | P |
| --- | --- | --- |
| FR-S1 | Nonlinear vehicle: bicycle + Pacejka + roll + bank + EPS + driver | P0 |
| FR-S2 | Fault injection with time: `Cf` drift, `m` change, `b_r`, `b_ax`, `b_ay`, `φ_b`, `θ_g`, `T_fric` change, hands-on torque | P0 |
| FR-S3 | Scenarios: circle (ISO 4138), step-steer, sine sweep (ISO 7401), EPS hands-off, lane change, long straight, mixed drive | P0 |
| FR-S4 | Write all Section 4.4 files in test-vehicle format, true values only in truth files | P0 |
| FR-S5 | Config file and seed; same inputs give identical files | P0 |
| FR-S6 | Write a closed-loop result file | P0 |
| FR-S7 | Logs use real names, units, per-signal rates, a separate `ego` and `gt` log per scenario. `c0`, `c1`, `T_req` only when the config asks | P0 |

### UI

| ID | Requirement | P |
| --- | --- | --- |
| FR-U1 | Three sidebars (A, D, O) switching with the tab; each Run updates only its tabs | P0 |
| FR-U2 | Upload every Section 4.4 file; check columns after preprocessing, before running | P0 |
| FR-U3 | Each tab has estimate vs reference plots and an error table. Only `Reference` rows show Pass / Fail. `Approximate reference` rows show a value only. `No reference` rows show the estimate with the reference left empty | P0 |
| FR-U4 | Sidebar O shows where start values come from | P0 |
| FR-U5 | Adjust gate and hands-on thresholds, hysteresis | P1 |
| FR-U6 | Export plots and tables | P1 |
| FR-U7 | 2D top-down vehicle plot | P2 |
| FR-U8 | On upload, run M12. Estimators read the `ego` log only | P0 |
| FR-U9 | Output-error panel in (a), (c), (d): predicted vs `gt`, with tier | P0 |
| FR-U10 | Road slope, Driver steering torque as overlay labelled "ECU baseline, not reference". Never scored | P0 |
| FR-U11 | (b): no `c0`, `c1` → disable camera-corrected observer, show notice, don't fail | P0 |
| FR-U12 | (d): no `T_req` → identify motor torque → angle, show that controller-interface latency can't be identified | P0 |

### Report

| ID | Requirement | P |
| --- | --- | --- |
| FR-R1 | Recommend the models for the L2 lateral feature | P0 |

---

## 6. Non-Functional Requirements

| Group | Requirement |
| --- | --- |
| **Real-time** | Exact 10 ms cycle, stable compute, no dynamic allocation in the main loop |
| **Compute** | Small matrices, few states; record measured runtime |
| **Existing sensors only** | Estimators read `ego` only |
| **Robustness** | Tolerate noise, bias, brief camera loss (if present); don't diverge on poor data |
| **Parameter stability** | No drift on straight driving; bounds on `Cf/m`, `Cr/m` |
| **Safety** | Output a validity flag; fall back to nominal when unreliable |
| **Reproducibility** | Fixed seed, file-based config; same files give same UI results |
| **Maintainability** | Modular code (M1–M12), docstrings, unit tests |
| **Usability** | Runs on a regular machine; README for UI and simulator |
| **Traceability** | Each technique has a source (paper, standard, open-source code) |
| **Standards** | ISO 4138, ISO 7401, UN R79, ISO 11270 |

---

## 7. Acceptance Criteria

Checked on simulator files unless real logs with references exist. On real logs, only `Reference` metrics can pass or fail. AC-01, AC-03, AC-04, AC-06 to AC-09 need simulator truth.

| ID | Criterion | How to verify |
| --- | --- | --- |
| AC-01 | `Cf0`, `Cr0`, `K_us` (plus `Iz` if estimated) within Section 3 on ≥ 3 simulated vehicles | Compare with reference parameters |
| AC-02 | `β` RMSE meets target in step-steer and lane change | Plot + RMSE table |
| AC-03 | `φ_b` of 3° with `a_y` of 0.5 m/s²: error ≤ 0.5°, not reported as a curve | Banked road with/without curve |
| AC-04 | `b_r` of 0.3 °/s estimated after convergence | Inject bias |
| AC-05 | Gate closed: `Cf/m`, `Cr/m` unchanged for ≥ 60 s of straight driving | Parameter log |
| AC-06 | 10% `Cf` drop (80 000 → 72 000 N/rad at `m` = 1650 kg, `Cf/m` 48.5 → 43.6 N/rad/kg) detected in a curve; σ falls; converges in time | `Cf` drift scenario |
| AC-07 | After a mass increase, `Cf/m`, `Cr/m`, `K_us` track within targets; `m` not estimated | Load change scenario |
| AC-08 | `τ_d`, `f_bw`, `T_fric` within 10%; model reproduces the sine sweep | Prediction vs log |
| AC-09 | `1.00 − 0.30 − 0.10 = 0.60 Nm` → hands-on YES; hands off → NO, no significant false positives | Hands-on/off scenarios |
| AC-10 | Driver + EPS + vehicle closed loop is stable, reproduces driver–controller interaction | Simulator + tab (e) |
| AC-11 | Exact 10 ms cycle, compute time reported | Profiling |
| AC-12 | UI shows (a)–(e); each Run updates only its tabs | Demo |
| AC-13 | Deliverables: 1-page problem statement, 3–5 reference comparison, proposal + ≥ 1 rejected alternative, prototype + plots, risks, repo, 20-minute presentation | Checklist |
| AC-14 | Simulator files load; missing required column blocks; unknown column warns; no reference shows No reference; missing `gt` log runs with every row No reference | File tests |
| AC-15 | Missing measured row (`m`, `lf`, `lr`, `steering_ratio`, each in turn) → error naming it, Run blocked, no estimate | Upload with one row removed |
| AC-16 | Real-format `ego` and `gt` logs with mixed rates load and join on `t`: SI on a 100 Hz grid; estimators see no `gt` or `_ref` data | Loader tests |
| AC-17 | `_ref` derived as in `signal-mapping.md`; approximate or missing reference never shows Pass/Fail | Loader tests + demo |
| AC-18 | No `c0`, `c1`: (b) runs, camera observer disabled, notice shown | Demo, real column set |
| AC-19 | No `T_req`: (d) runs from motor torque → angle, notice shown | Demo, real column set |
| AC-20 | (a), (c), (d) show predicted vs `gt`. Baselines only as labelled overlays | Demo |

---

## 8. Risks

| # | Risk | Level | Mitigation |
| --- | --- | --- | --- |
| R1 | `φ_b`, `β`, `Cf` error can't be separated; nor `m` from `Cf`, `Cr` on lateral data | High | Observability analysis, priors, gate, measured `m`, `lf`, `lr`; camera constraint only if available (R18) |
| R2 | Estimator diverges or drifts on poor data | High | Gate, bounded forgetting, freeze, clamps |
| R3 | Works in simulation, not on a real vehicle | High | Plant differs from estimator model; same file format for real logs |
| R4 | Noise/bias; camera loses lane if present | Medium | Bias removal with Standstill, observer blend, nominal fallback |
| R5 | EKF/UKF/MHE too costly for the ECU | Medium | Prioritise EKF + RLS; MHE for comparison; measure runtime |
| R6 | Wrong `T_aligning`/`T_fric` → false hands-on | Medium | Careful EPS ID, hysteresis, configurable thresholds |
| R7 | `τ_d`, `δ_rate` limit controller bandwidth | Medium | Include EPS figures in controller recommendations |
| R8 | Nominal set depends on manoeuvre quality | Medium | Standard procedure, data richness check, measured `m`, `lf`, `lr` |
| R9 | No real log yet (layout assumed); thresholds unconfirmed | Medium | Agree thresholds with mentor; simulator default; layout assumption only in M12 |
| R10 | Large scope for the internship | High | P0 first, (b)+(c) first, (d)+(e) at minimum level |
| R11 | Production safety/calibration (ISO 26262) not addressed | Low–Medium | State as open in the report; out of scope |
| R12 | Reference has its own error and time offset (e.g. GNSS/INS `β` error 0.1–0.2°) | Medium | Align on `t`; check `ego`/`gt` clock offset; report reference accuracy |
| R13 | UI has no data without the simulator | High | Straight and circle scenarios first (Week 1); freeze the format |
| R14 | `m`, `lf`, `lr` not identifiable from lateral data | Medium | Required measured inputs, not scored (FR-A5) |
| R15 | Static `i_s` ignores variable-ratio racks and compliance; biases `Cf0`, `Cr0`, `K_us` | Low | Enough for small L2 angles; check with FR-A6 |
| R16 | (e) aligning torque uses nominal `m`, off by up to the passenger load | Medium | Hysteresis, thresholds (R6); report in load scenario |
| R17 | `Iz/m`, `lf`, `lr` at nominal are off with far-from-CoG load (e.g. heavy boot) | Medium | State assumption (FR-B6); report in load scenario |
| R18 | No `c0`, `c1`: camera observer can't run; R1 loses its camera constraint and Week 2 fallback | High | Ask if another signal group has them; priors; notice (FR-U11) |
| R19 | No `T_req`: controller-interface latency (US-06) can't be identified | High | Report motor torque to angle, labelled (FR-D3); ask for logs with the request |
| R20 | Robot-driven tests: Steering torque includes robot torque, hands-off assumption fails, motor reacts to motion. Biased `J_c`, `τ_d`, `f_bw`; no human data for (e) | High | Validate (d), (e) on simulator; real (d) by output error only; ask for hands-off or human logs |
| R21 | gt frame unknown: gravity in acceleration, velocity point (`β` at CoG differs by `r · d / v`), signs | Medium | Keep `a_x`, `a_y` bias approximate; ask mentor; check signs on a known manoeuvre |
| R22 | Only approximate bank/grade references: AC-03 can't be confirmed on real data | Medium | Confirm on simulator; show value only on real data |
| R23 | Measured `m`, `lf`, `lr`, `i_s` not provided; AC-15 blocks Run (a) | High | Ask mentor early; simulator supplies them meanwhile |
| R24 | Output error can hide wrong parameters; 50 Hz `T_EPS` gives 20 ms timing vs about 3 ms `τ_d` target (10% of 30 ms) | Medium | Report as indirect; parameter accuracy on simulator only; state the timing limit |

### Open questions

General:

- Who sets the metric thresholds (Section 3)?
- When do real logs arrive, and in what layout (time column? do the `ego` and `gt` files share a clock?)
- Target ECU and compute budget?
- Is `Iz` identifiable from manoeuvres on every variant, or must it be measured?
- Are `m`, `lf`, `lr`, `i_s` acceptable as measured inputs, given the brief says "identified from manoeuvres"?
- Default hands-on threshold?
- The brief says "adapt mass". Is ratio adaptation (`Cf/m`, `Cr/m`) acceptable?

From the real signal list:

- **`m` longitudinally?** Motor torque, brake torque and wheel speeds may make `m` observable (gear ratio = motor speed / wheel angular speed; tyre radius = wheel speed / wheel angular speed). Limits: drag, rolling resistance, Road slope accuracy. (c) unchanged until answered.
- **Camera:** the list's first row says `Motion`. Are `c0`, `c1` in another group?
- **`T_req`:** can we get logs with the controller request?
- **Robot:** are all logs robot-driven? Any hands-off or human-driven sections? Is robot torque in Steering torque? Without a human, `k_arm`, `B_arm`, `τ_arm`, preview and hands-on can't be validated on real data.
- **gt frame:** does gt acceleration include gravity? Roll/pitch relative to road or horizon? Where is velocity measured? Sign conventions?
- **Measured parameters:** will they be provided? `signal-mapping.md` suggests `m`, `i_s` could be estimated instead.
- **gt as input:** may offline identification read `gt`? Mapping tables list it for (a) `Cf0`, `Cr0`.
- **Steering motor torque:** at the motor or the column? Scaled by a gear ratio?
- **Steering robot angle:** same zero and scale as Steering wheel angle? (d) output error assumes so.
- **Output-error targets:** is ≤ 5% of amplitude acceptable?
