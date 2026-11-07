# PRD: Vehicle Dynamics Parameter Identification & Online State Estimation

**Version:** 0.6 (draft) | **Part of:** Intern Research Programme – L2/L2+ Lateral Feature, Group 2 **Product type:** Simulation prototype (Python/MATLAB) + technical proposal for production ECU

**Changelog:** `VDE-PRD-changelog.md`

---

## 1. Problem Statement

### 1.1 Problem

- Lateral control (LKA/LCA) based on the single-track (bicycle) model needs these parameters: `m`, `Iz`, `lf`, `lr`, `Cf`, `Cr`, `i_s` (steering ratio).
- About half of these parameters are not on the datasheet. Some change while driving (`Cf`, `Cr` with tyres/load/road surface; `m` with passengers).
- `β` (sideslip), `vy`, `φ_b` (bank), `θ_g` (grade), sensor biases `b_r`, `b_ax`, `b_ay` and `T_driver` are **not directly measured by any sensor**.
- Wrong parameters → lane centering **oscillates or lags**.
- The controller acts through the EPS, and the driver's hands act on the same steering column, so the EPS and the driver also need to be modelled.

### 1.2 Goal

Build a system that computes the unmeasurable quantities **using only existing sensors**. Nominal values are identified once per vehicle variant during development, and the online estimator adapts them throughout the vehicle's life.

### 1.3 Inputs / Outputs

|  | Content |
| --- | --- |
| **Input: production signals (`ego` columns)** | Steering wheel angle `δ_sw`, Steering wheel speed, Steering torque `T_sens`, Steering motor torque `T_EPS`, Longitudinal acceleration raw `a_x`, Lateral acceleration raw `a_y`, Yaw rate raw `r`, Vehicle speed `v`, 4 wheel speeds, Standstill, Road slope. Full list and units: `signal-mapping.md` |
| **Input: optional, not provided by current data** | Camera `c0`, `c1`; controller request `T_req` |
| **Input: measured parameters (part (a), required)** | `m`, `lf`, `lr` from scales and axle weighing; `i_s` from supplier data or turn plates / alignment rig; optionally `Iz`. Inputs to the fit, never scored |
| **Input: reference (validation only)** | `gt` columns in the log, from which `vy_ref`, `beta_ref`, `r_ref`, `bank_ref`, `grade_ref`, `ax_ref`, `ay_ref` and the bias references are derived. Simulator truth files (reference signals, reference parameters) are also accepted. Current data has no reference parameter file and no `T_driver_ref`, `hands_on_ref`. Never used by the estimator |
| **Nominal output (offline)** | Estimated `Cf0`, `Cr0`, `K_us` (understeer gradient), plus `Iz` when not measured; EPS parameters |
| **Slow output (online, slow)** | `Cf/m`, `Cr/m`, `K_us` + uncertainty σ |
| **State output (online, \~10 ms)** | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `T_driver`, hands-on flag |

### 1.4 Constraints

- The estimator reads `ego` columns only. `gt` columns and reference data are for scoring only.
- Must run on a production ECU (10 ms cycle, limited compute).
- Update slow parameters only when the data is informative enough (excitation gate).
- The estimator must separate `φ_b`/`θ_g` from `a_y`/`a_x` by itself.

### 1.5 Scope

- **In scope:** 5 parts (a)–(e), a simulator script that generates test data, a UI that loads CSV files and shows results, technical documentation.
- **Out of scope:** path planning (G1), Euro NCAP scenarios (G3), dead reckoning (G4), production code/AUTOSAR, testing on a real vehicle, the target and time-to-collision signals in the signal list. Real logs are used only if the mentor provides them.

---

## 2. User Stories + Use Cases

### 2.1 Personas

- **Controller engineer:** needs reliable `β`, `Cf/m`, `Cr/m` to tune LKA/LCA.
- **Calibration engineer:** runs track tests, needs the nominal parameter set.
- **Function/safety engineer:** needs hands-on/override logic and a confidence flag for the estimates.
- **Simulation engineer:** needs a driver model + EPS model to tune the closed loop, and generates test data with the simulator script.

### 2.2 User Stories

| ID | As a… | I want to… | So that… |
| --- | --- | --- | --- |
| US-01 | Calibration engineer | upload ISO 4138/7401 logs and get the nominal parameter set | I don't have to measure each parameter by hand |
| US-02 | Controller engineer | receive `β`, `vy` every 10 ms | the controller can compensate sideslip and reduce oscillation |
| US-03 | Controller engineer | receive `φ_b` and `θ_g` separately from `a_y`, `a_x` | a banked road is not mistaken for the vehicle entering a curve |
| US-04 | Controller engineer | have `Cf/m`, `Cr/m` update automatically when data is sufficient | the controller adapts when tyres change or passengers are added |
| US-05 | Controller engineer | have the system freeze parameters automatically when driving straight | parameter drift from uninformative data is avoided |
| US-06 | Controller engineer | know the EPS latency `τ_d`, bandwidth `f_bw` and rate limit `δ_rate` | I don't command beyond the actuator's capability |
| US-07 | Function engineer | know `T_driver` and the hands-on state | I can distinguish an intentional driver from disturbance |
| US-08 | Simulation engineer | run a driver model (preview + arm) on the same EPS column | I can tune the controller in closed loop |
| US-09 | Reviewer | upload logs with reference data and see estimate vs reference with pass/fail | I can quickly assess convergence and error |
| US-10 | Simulation engineer | generate logs with chosen scenarios and faults, in the same format as a test vehicle | the same UI and scoring work on synthetic and real data |

### 2.3 Main Use Cases

**UC-01: Nominal identification (offline)**

- Actor: Calibration engineer.
- Flow: in Sidebar A, upload one production log per manoeuvre (Circle ISO 4138, Step-steer ISO 7401, Sine sweep ISO 7401), the required measured parameters file and an optional reference parameters file → Run (a) → nominal set + fit report.
- `m`, `lf`, `lr` (scales, axle weighing) and `i_s` (supplier data, turn plates / alignment rig) come from the measured file. They are inputs and are not scored. `Iz` is treated the same way when present in that file, and is estimated and scored when absent.
- Example: circle log with Steering wheel angle `δ_sw=28°`, `a_y=2.0 m/s²`, Vehicle speed `50.4 km/h` (`v=14 m/s`) → `K_us ≈ 2.1 °/g`.
- Without reference parameters, the estimates are checked by output error: simulate the fitted model and compare `r`, `vy`, `a_y` with the `gt` columns.

**UC-02: Online state estimation**

- In Sidebar O, upload a normal-driving log. `gt` columns, if present, become the reference side automatically → Run online. Every 10 ms: bias removal → EKF/UKF → `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`.
- Example: t=12.00 s, `a_y=0.50` on a road with 2.9° bank → the estimator returns `φ_b≈2.9°`, `β≈0.1°`.

**UC-03: Slow parameter adaptation**

- Same run as UC-02. Gate opens (`a_y_corr > 1` and `v > 8`) → RLS updates `Cf/m`, `Cr/m` → gate closes → values are held.
- Example: t=20–25 s entering a curve, `Cf/m` drops from 48.5 to 43.6 N/rad/kg, σ drops from 4.8 to 1.8 N/rad/kg. On the highway the values stay unchanged.

**UC-04: EPS identification (offline)**

- In Sidebar D, upload EPS logs (step, sine sweep, slow ramp) and optional EPS bench reference parameters → Run (d) → column inertia `J_c`, friction `T_fric`, torsion stiffness `k_tb`, latency `τ_d`, bandwidth `f_bw`, rate limit `δ_rate`.
- With `T_req` in the log (hands-off simulator data), `τ_d` is the delay from request to steering response.
- Without `T_req` (current data: robot-driven), identification runs from Steering motor torque to Steering wheel angle. The UI notes that controller-interface latency cannot be identified, and `τ_d` covers only motor torque to angle. See R19, R20.

**UC-05: Driver torque and hands-on (online)**

- Same run as UC-02. `T_driver = T_sens − T_EPS − T_aligning`, with `T_sens` = Steering torque and `T_EPS` = Steering motor torque. Above the threshold → hands-on = YES. Driver steering torque is shown only as an ECU baseline.
- Example: `1.00 − 0.30 − 0.10 = 0.60 Nm` → hands-on.

**UC-06: Closed-loop simulation**

- The simulator script runs driver model + EPS + vehicle (Pacejka + roll + bank) on the same steering column, with injected faults, and writes a closed-loop result file. The UI tab (e) loads and plots it.

**UC-07: Test data generation**

- The simulator script reads a config (vehicle, scenario, faults with injection time, noise, seed) and writes logs with the real column names, units, rates and `ego` / `gt` split, plus measured parameters and truth files. These files are uploaded to the UI exactly like test-vehicle logs.

---

## 3. Success Metrics

> The thresholds below are **initial proposals**. Each metric has a reference tier, which depends on where the reference comes from.

| Tier | Source | Status shown |
| --- | --- | --- |
| `Reference` | Direct `gt` signal, or simulator truth | Pass / Fail |
| `Approximate reference` | `gt` signal that also contains another effect | Value only, never Pass / Fail |
| `No reference` | Nothing to compare with | No value, never Pass / Fail |

The last column gives the tier on current real data. On simulator data, every metric has simulator truth, so its tier is `Reference`. Metrics marked "not needed" compare a result with itself or with a time budget.

| Group | Metric | Proposed target | Tier on current real data |
| --- | --- | --- | --- |
| Nominal (a) | `m`, `lf`, `lr`, `i_s` | Not applicable (measured input) | Not applicable |
| Nominal (a) | Error of `Iz` vs reference, only when estimated | ≤ 5% | No reference |
| Nominal (a) | Error of `Cf0`, `Cr0`, `K_us` | ≤ 10% | No reference |
| Nominal (a) | Output error: predicted `r`, `vy` vs `gt` Ego yaw rate, Ego lateral velocity | ≤ 5% of amplitude (new) | Reference |
| Nominal (a) | Output error: predicted `a_y` vs `gt` Ego lateral acceleration | ≤ 5% of amplitude (new) | Approximate reference |
| State (b) | `β` RMSE (moderate manoeuvre, `a_y` ≤ 4 m/s²) | ≤ 0.3° | Reference |
| State (b) | Steady-state `φ_b` error | ≤ 0.5° | Approximate reference (gt roll = bank + body roll) |
| State (b) | `θ_g` error | Target not set | Approximate reference (gt pitch = grade + body pitch) |
| State (b) | `b_r` error after convergence | ≤ 0.1 °/s | Reference |
| State (b) | `b_ax`, `b_ay` error after convergence | Target not set | Approximate reference (gravity in gt acceleration unknown) |
| Slow (c) | `Cf/m`, `Cr/m` error after convergence | ≤ 10% | No reference |
| Slow (c) | Output error, gate open: predicted `r`, `vy` vs `gt` | ≤ 5% of amplitude (new) | Reference |
| Slow (c) | Output error, gate open: predicted `a_y` vs `gt` | ≤ 5% of amplitude (new) | Approximate reference |
| Slow (c) | Convergence time when gate is open | ≤ 10 s | Not needed (settling of the estimate) |
| Slow (c) | Parameter drift on long straight driving (gate closed) | ≈ 0 (unchanged) | Not needed |
| EPS (d) | `τ_d` / `f_bw` error | ≤ 10% | No reference |
| EPS (d) | Predicted vs actual steering angle error (sine sweep), vs `gt` Steering robot angle | ≤ 5% of amplitude | Reference |
| Driver (e) | `T_driver` vs Driver steering torque | Report only | ECU baseline, not a reference |
| Driver (e) | Hands-on detection delay | ≤ 200 ms | No reference |
| Driver (e) | False hands-on rate when hands are off the wheel | < 1% of the time | No reference |
| System | Compute time per cycle | ≤ 1 ms on target hardware (to be fixed later) | Not needed |
| Deliverable | All 5 features, demo, repo, 20-minute presentation | 100% | Not needed |

Output error is an indirect check. A good fit shows the model reproduces the vehicle in these manoeuvres, but it does not prove each parameter value, because errors in different parameters can cancel (R24).

---

## 4. Technical Architecture

### 4.1 Overall flow

```mermaid
flowchart LR
    subgraph DATA[Data sources]
        SIM["Simulator script M10<br/>scenario, faults, noise, seed"]
        VEH["Test vehicle<br/>+ reference instruments"]
    end
    F["CSV files<br/>ego + gt columns"]
    SIM --> F
    VEH --> F
    P["M12 Log Loader<br/>rename, convert, 100 Hz,<br/>split ego / gt"]
    F --> P
    subgraph OFF[Offline - once per variant]
        A["(a) Nominal identification"]
        D["(d) EPS identification"]
    end
    subgraph ON[Online estimator - 10 ms]
        B0["0. Bias removal"]
        B1["1. Predict: bicycle + roll + EPS"]
        B2["2. Correct: EKF/UKF"]
        B3{"3. Excitation gate"}
        B4["4. Adapt Cf/m, Cr/m (RLS forgetting)"]
        B5["5. Freeze params"]
        B0 --> B1 --> B2 --> B3
        B3 -- yes --> B4
        B3 -- no --> B5
        B4 -.-> B1
        B5 -.-> B1
    end
    P -->|ego only| A & D
    P -->|ego only| B0
    P -->|gt, refs| S["Scoring: tier, output error"]
    A -->|start values| B1
    D -->|EPS model| B1
    B2 --> C1["L2 lateral controller<br/>hands-on / override"]
    B4 --> C1
```

### 4.2 Modules

| Module | Function | Key technique |
| --- | --- | --- |
| M1 Offline Identifier | Find the nominal set | Least squares, frequency-response fit, ISO 4138/7401, with measured `m`, `lf`, `lr`, `i_s` as fixed inputs |
| M2 Bias Removal | Subtract `b_r`, `b_ax`, `b_ay` | Average while the Standstill flag is set / steady straight driving |
| M3 State Estimator | `β`, `vy`, `φ_b`, `θ_g`, `T_driver` | EKF/UKF on bicycle + roll model |
| M4 Sideslip Observer Blend | Select/blend observers by excitation | Model-based Kalman + kinematic (`a_y − v·r`). Camera `c0`, `c1` correction only when present in the log |
| M5 Excitation Gate | Decide whether to update parameters | Thresholds on `a_y_corr`, `v`, information richness |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m`, and output `K_us` | RLS with forgetting factor (compare with dual KF / MHE) |
| M7 EPS Model | Model column (`J_c`, `B_c`, `k_tb`), `T_fric`, assist map, `τ_d` | 1–2 mass system, Coulomb/Stribeck friction |
| M8 Driver Model | Simulate the driver | Two-point preview + neuromuscular arm (`k_arm`, `B_arm`, `τ_arm`) |
| M9 Driver Torque Estimator | `T_driver`, hands-on | `T_sens − T_EPS − T_aligning` (`T_EPS` = Steering motor torque) + threshold/hysteresis |
| M10 Simulator Script | Nonlinear plant and data generator, run outside the UI | Bicycle + Pacejka + roll DoF + banked road + EPS column + driver; fault injection; writes logs with the real column names and units, truth files and closed-loop files |
| M11 UI | Load files, run (a), (d) and online, show results | Per-tab sidebars, estimate vs reference plots, output-error panels, tiered tables |
| M12 Log Loader | Read, check and preprocess CSV files | Column check, rename to internal symbols, SI conversion, resample to 100 Hz, `ego` / `gt` split, `_ref` derivation (`signal-mapping.md`) |

### 4.3 Models & signals

- **Vehicle:** single-track + roll + road bank `φ_b` / grade `θ_g`.
- **Tyre:** Pacejka (plant), linear, in ratio form `Cf/m`, `Cr/m` (estimator).
- **Interface:** CSV, each row is one time record, each column is one signal. Raw logs have mixed rates (25, 50, 100 Hz) and vehicle units (km/h, deg, deg/s, %). After M12 everything is SI at 100 Hz (10 ms). Parameter files have one row per parameter.
- **Steering angle:** logs carry the handwheel angle `δ_sw`. Models use the road-wheel angle `δ = δ_sw / i_s`.
- **Proposed stack:** Python (NumPy/SciPy, filterpy or custom), Dash for the UI. Consider a code structure that is easy to port to C.

### 4.4 Data files

Column names are the signal names in `signal-mapping.md`, which also gives the units and rates. The assumed file layout (one wide CSV per test, time column `t` in seconds) is to be confirmed when a real log arrives.

| File | Used by | Columns | Required |
| --- | --- | --- | --- |
| Nominal logs (one per manoeuvre: circle, step-steer, sine sweep) | (a) | `t`, Steering wheel angle, Lateral acceleration raw, Yaw rate raw, Vehicle speed | Yes |
| EPS logs (step, sine sweep, slow ramp). Robot-driven on current data | (d) | `t`, Steering wheel angle, Steering wheel speed, Steering torque, Steering motor torque, Vehicle speed. Optional: `T_req` (not provided by current data) | Yes |
| Online log, normal driving | (b)(c)(e) | `t`, Steering wheel angle, Longitudinal acceleration raw, Lateral acceleration raw, Yaw rate raw, Vehicle speed. (e) also needs Steering wheel speed, Steering torque, Steering motor torque. Optional: Standstill, 4 wheel speeds, Road slope, Driver steering torque, `c0`, `c1` (not provided by current data) | Yes |
| `gt` columns, in the same log | Scoring only | Any `gt` signal in `signal-mapping.md` | No |
| Measured parameters | (a) | `parameter, value, source`. Required rows: `m`, `lf`, `lr`, `steering_ratio`. Optional row: `Iz`. **Not provided by current data** (open question) | Yes |
| Simulator truth signals | (b)(c)(e) | `t` + any of `beta_ref, vy_ref, bank_ref, grade_ref, r_ref, ax_ref, ay_ref, T_driver_ref, hands_on_ref`. **Not provided by current data**; only the simulator writes it | No |
| Reference parameters | (a), (d), (c) | `parameter, value, source` (e.g. `Cf0`, `Iz`, `eps_latency_ms`; for (c), `m` with passengers, `Cf`, `Cr`). **Not provided by current data**; only the simulator writes it | No |
| Nominal set / EPS parameters (override) | (b)(c)(e) | `parameter, value` | No |
| Closed-loop result | (e) | `t, T_driver_model, T_EPS, lateral_offset` | No |

Rules:
- M12 preprocesses every log before anything else reads it. Estimators receive `ego` columns only. `gt` columns reach scoring only.
- `_ref` columns are derived from `gt` automatically (`signal-mapping.md`, Section 4): direct for `vy_ref`, `beta_ref`, `r_ref`, `b_r`; approximate for `bank_ref`, `grade_ref`, `ax_ref`, `ay_ref`, `b_ax`, `b_ay`.
- A simulator truth column replaces the column derived from `gt`, and has the `Reference` tier. Bias references for `b_r`, `b_ax`, `b_ay` are computed as `r − r_ref`, `a_x − ax_ref`, `a_y − ay_ref`.
- A missing required column blocks the run. An unknown column shows a warning.
- A missing `c0`, `c1` disables the camera-corrected observer and shows a notice (FR-U11). A missing `T_req` switches (d) to Steering motor torque → Steering wheel angle and shows a notice (FR-U12). Neither blocks the run.
- A missing required row in the measured parameters file (`m`, `lf`, `lr` or `steering_ratio`) gives an error naming the row and blocks Run (a). An `Iz` row switches `Iz` from estimated to measured. A measured parameter is not scored, even if the reference parameters file also lists it.
- For (c), reference ratios are computed as `Cf/m` and `Cr/m` from the reference parameters. If `m` or the stiffness is missing, that ratio reports No reference.
- The simulator script writes all files in this format, with the same names, units, rates and split as the signal list. Its true values appear in the truth files, never as extra `ego` or `gt` columns.

### 4.5 UI description

#### 4.5.1 Form

- **Web dashboard** (Dash), running locally on a regular machine.
- **No** simulation inside the UI. Data comes from uploaded files only.
- **No** 3D world or road graphics. Reviewers need to see *estimate vs reference* and convergence, and time plots do that better.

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

Run (a) and (d) first. If they have not been run, Sidebar O uses an uploaded nominal set or EPS parameters file.

#### 4.5.3 Layout

```
┌──────────────┬──────────────────────────────────────────────┐
│ SIDEBAR      │ [ (a) Nominal | (b) State | (c) Slow |       │
│ (changes     │   (d) EPS | (e) Driver ]                     │
│  with tab)   ├──────────────────────────────────────────────┤
│              │  Plot: estimate / reference / error          │
│              │  Panel: output error, predicted vs gt        │
│ File inputs  │                                              │
│ Settings     │  Table: error, convergence time              │
│              │    (Reference: Pass / Fail;                  │
│              │     Approximate reference; No reference)     │
│ [ Run ]      │                                              │
└──────────────┴──────────────────────────────────────────────┘
```

#### 4.5.4 Sidebars

| Sidebar | Tabs | Content | Run |
| --- | --- | --- | --- |
| A | (a) | Production logs: Circle, Step-steer, Sine sweep. Measured parameters (required). Reference parameters (optional, for scoring only, not provided by current data) | Runs (a) only |
| D | (d) | Logs: Step, Sine sweep, Slow ramp (robot-driven on current data). Reference parameters (optional, not provided by current data) | Runs (d) only |
| O | (b)(c)(e) | Log with `ego` and optional `gt` columns. Simulator truth signals and reference parameters (optional, not provided by current data). Start values status (from (a) / (d) or override files). Thresholds: gate `a_y_corr`, `v`; hands-on threshold and hysteresis | Runs (b), (c), (e) together |

#### 4.5.5 Content of each tab

| Tab | Displays |
| --- | --- |
| (a) Nominal | Nominal table with 8 rows (`m`, `Iz`, `lf`, `lr`, `Cf0`, `Cr0`, `K_us`, `i_s`): reference / estimate / error %. Plot of `a_y` vs `δ` with fit line to obtain `K_us`. Output-error panel: predicted `r`, `vy`, `a_y` vs `gt`. Measured rows (`m`, `lf`, `lr`, `i_s`, and `Iz` when in the measured file) show the uploaded value and the status "Measured, not scored", with no reference, error or target |
| (b) State | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`: estimate vs reference vs error, each labelled with its tier. Road slope overlay on `θ_g`, labelled "ECU baseline, not reference". Notice when the camera-corrected observer is disabled |
| (c) Slow | `Cf/m`, `Cr/m` (N/rad/kg) with σ, and `K_us`; `m` is not estimated; gate open/closed regions shaded; shows parameters staying constant on straight driving. Output-error panel: predicted `r`, `vy`, `a_y` vs `gt`, gate-open samples |
| (d) EPS | Output-error panel: predicted steering angle vs `gt` Steering robot angle (sine sweep); table of `τ_d`, `f_bw`, `T_fric`, `δ_rate`. Notice when `T_req` is missing |
| (e) Driver | On-vehicle view: `T_driver` estimate vs reference if one exists, Driver steering torque overlay labelled "ECU baseline, not reference", hands-on flag, components `T_sens`, `T_EPS`, `T_aligning`. Closed-loop view: plots from the uploaded closed-loop result |

#### 4.5.6 Example (AC-03)

1. Simulator script: scenario = straight road, fault = `φ_b` of 3°, default noise → writes production log and reference signals.
2. Tab (b), Sidebar O: upload both files → **Run online**.
3. Measured `a_y` ≈ 0.50 m/s², `φ_b` estimate converges to ≈ 2.9°.
4. The table reports `φ_b` error ≤ 0.5° (green) → pass.

The simulator truth makes this a `Reference` metric. On a real log the same row compares with gt roll, so it shows `Approximate reference` with no pass or fail.

---

## 5. Feature Requirements

Priority: **P0** = mandatory, **P1** = should have, **P2** = if time permits.

### (a) Nominal identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-A1 | Read ISO 4138 circle logs, compute `K_us` from `a_y` vs `δ`, with `δ = δ_sw / i_s` | P0 |
| FR-A2 | Read ISO 7401 step-steer / sine-sweep logs, fit the bicycle model | P0 |
| FR-A3 | Output estimated `Cf0`, `Cr0`, `K_us`, plus `Iz` when not measured. `m`, `lf`, `lr`, `i_s` are measured inputs | P0 |
| FR-A4 | Report fit quality (residual, uncertainty) | P1 |
| FR-A5 | Upload a measured parameters file. Required rows: `m`, `lf`, `lr`, `steering_ratio`; optional row: `Iz`. A missing required row gives an error naming the row and blocks the run (AC-15). Measured rows are inputs to the fit and are marked "Measured, not scored" | P0 |
| FR-A6 | Optional, unscored consistency check from a low-speed circle: `δ_sw / i_s ≈ L / R`, with `R = v / r` and `L = lf + lr`. Warn if the measured `i_s` disagrees by more than a set tolerance. It never changes the measured value | P1 |

### (b) State estimation

| ID | Requirement | P |
| --- | --- | --- |
| FR-B1 | Estimate `β`, `vy` every 10 ms | P0 |
| FR-B2 | Estimate `φ_b` and `θ_g` as slow states | P0 |
| FR-B3 | Estimate `b_r`, `b_ax`, `b_ay`; initialise while the Standstill flag is set, or on straight driving | P0 |
| FR-B4 | Observer blend: model-based vs kinematic, blended by excitation. The camera-corrected kinematic observer runs only when `c0`, `c1` are present | P1 |
| FR-B5 | Use camera `c0`, `c1` as a cross-check, when present in the log (not provided by current data) | P1 |
| FR-B6 | Observability analysis: what can and cannot be separated (`φ_b` / `β` / `Cf` error; `m` vs `Cf`, `Cr`, where lateral data alone gives only ratios such as `Cf/m`, so (a) measures `m` and (c) adapts the ratios). State the `Iz/m` assumption: held at nominal, so `Cf/Iz = (Cf/m) / (Iz/m)` | P0 |

### (c) Slow parameter adaptation

**Decision: (c) estimates `Cf/m` and `Cr/m` (N/rad/kg). It does not estimate `m`, `Cf` or `Cr`.**

- Online, with only the production sensors, `m` cannot be separated from `Cf` and `Cr`. Lateral signals only show ratios: `v_y` and `a_y` depend on `Cf/m` and `Cr/m`; yaw depends on `Cf/Iz` and `Cr/Iz`.
- Example: +300 kg of passengers with `Cf`, `Cr` up by the same 18% gives identical `a_y` and `r` (always in steady state; in transients when `Iz` scales with `m`, which is the `Iz/m` assumption below).
- Part (a) avoids this with scales (`m` measured). Part (c) has no scales while driving.
- Yaw terms: `Iz/m` (radius of gyration squared) is held at its nominal value from (a), so `Cf/Iz = (Cf/m) / (Iz/m)`. `lf`, `lr` are held at nominal (passenger CoG shift ignored).
- `K_us` is still output: `K_us = (1/L) · (lr / (Cf/m) − lf / (Cr/m))` needs only the ratios.
- The lateral controller only needs these ratios, so nothing is lost for LKA/LCA.
- Start values are `Cf0/m` and `Cr0/m` from (a).
- Known limits: R16, R17.

| ID | Requirement | P |
| --- | --- | --- |
| FR-C1 | Excitation gate (default `a_y_corr > 1 m/s²` and `v > 8 m/s`, configurable) | P0 |
| FR-C2 | RLS with forgetting for `Cf/m`, `Cr/m` | P0 |
| FR-C3 | Freeze parameters when the gate is closed | P0 |
| FR-C4 | Compute `a_y_corr` and `r_corr` after subtracting `φ_b` and `b_r`, `b_ay` | P0 |
| FR-C5 | Output σ for `Cf/m` and `Cr/m` | P1 |
| FR-C6 | For adapting `Cf/m`, `Cr/m`, compare with at least 1 alternative (dual KF or MHE) and document the reason for rejection | P0 |

### (d) EPS model & identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-D1 | 1–2 mass column model: inertia `J_c`, damping `B_c`, Coulomb/Stribeck friction (`T_fric`), torsion bar `k_tb` | P0 |
| FR-D2 | Identify from step, sine sweep and slow ramp. Input is `T_req` when present (hands off), otherwise Steering motor torque, with the output in both cases being Steering wheel angle | P0 |
| FR-D3 | Output `τ_d`, `f_bw`, `δ_rate`. Without `T_req`, `τ_d` means motor torque to angle only, and is labelled so | P0 |
| FR-D4 | Compute aligning torque from the tyre model, closing the loop to the vehicle | P1 |
| FR-D5 | Model the assist map | P1 |

### (e) Driver model

| ID | Requirement | P |
| --- | --- | --- |
| FR-E1 | Preview driver (two-point or optimal preview) in the simulator script | P0 |
| FR-E2 | Arm model: stiffness `k_arm`, damping `B_arm`, reaction delay `τ_arm`, acting on the same column as the EPS | P0 |
| FR-E3 | Online estimation of `T_driver = T_sens − T_EPS − T_aligning`, with `T_EPS` from Steering motor torque. Driver steering torque is not an input | P0 |
| FR-E4 | Hands-on and override detection (threshold + hysteresis) | P0 |
| FR-E5 | Analyse the effect of driver impedance on the closed loop | P2 |

### Simulator script

| ID | Requirement | P |
| --- | --- | --- |
| FR-S1 | Nonlinear reference vehicle: bicycle + Pacejka + roll DoF + banked road + EPS column + driver | P0 |
| FR-S2 | Fault injection with injection time: `Cf` drift, `m` change, `b_r`, `b_ax`, `b_ay`, `φ_b`, `θ_g`, `T_fric` change, hands-on torque | P0 |
| FR-S3 | Scenarios: circle (ISO 4138), step-steer and sine sweep (ISO 7401), EPS hands-off tests, lane change, long straight, mixed drive (straight → curve → straight) | P0 |
| FR-S4 | Write all files of Section 4.4 in the same format as a test vehicle, with true values only in truth files | P0 |
| FR-S5 | Config file and seed; same config and seed give identical files | P0 |
| FR-S6 | Write a closed-loop result file (driver + EPS + vehicle) | P0 |
| FR-S7 | Logs use the real column names, units, per-signal rates and `ego` / `gt` split from `signal-mapping.md`. `c0`, `c1`, `T_req` are written only when the scenario config asks for them | P0 |

### UI

| ID | Requirement | P |
| --- | --- | --- |
| FR-U1 | Three sidebars (A, D, O) that switch with the active tab; each has its own Run that updates only its tabs | P0 |
| FR-U2 | File upload for every file in Section 4.4; check columns after preprocessing, before running | P0 |
| FR-U3 | Each tab (a)–(e) has an estimate vs reference plot and an error table. Rows with the `Reference` tier are coloured by the Section 3 thresholds as Pass / Fail. Other rows show `Approximate reference` or `No reference`, never Pass / Fail | P0 |
| FR-U4 | Sidebar O shows where start values come from: from (a)/(d) or override files | P0 |
| FR-U5 | Adjust excitation gate and hands-on thresholds (including hysteresis) | P1 |
| FR-U6 | Export plots and result tables | P1 |
| FR-U7 | 2D top-down vehicle plot (simple animation) | P2 |
| FR-U8 | On upload, run M12: rename signals, convert units, resample to 100 Hz, split `ego` / `gt`, derive `_ref` columns. Estimators read `ego` only | P0 |
| FR-U9 | Output-error panel in tabs (a), (c), (d): predicted vs `gt` signal, with its tier | P0 |
| FR-U10 | Road slope and Driver steering torque as a separate overlay labelled "ECU baseline, not reference". Never scored | P0 |
| FR-U11 | (b): when `c0`, `c1` are missing, disable the camera-corrected observer and show a notice instead of failing | P0 |
| FR-U12 | (d): when `T_req` is missing, identify from Steering motor torque → Steering wheel angle and show a notice that controller-interface latency cannot be identified | P0 |

### Report

| ID | Requirement | P |
| --- | --- | --- |
| FR-R1 | Recommend the set of models to put into the L2 lateral feature | P0 |

---

## 6. Non-Functional Requirements

| Group | Requirement |
| --- | --- |
| **Real-time** | The estimator runs on an exact 10 ms cycle; compute time is stable, with no dynamic allocation in the main loop |
| **Compute** | Compact design (small matrices, limited number of states) to be feasible on an ECU; record the measured runtime |
| **Existing sensors only** | The estimator reads `ego` columns only (`signal-mapping.md`). `gt` columns and reference data are used only for scoring |
| **Robustness** | Tolerate sensor noise, bias, and brief camera signal loss when a camera is present; do not diverge when data is poor |
| **Parameter stability** | No drift on straight driving; upper/lower bounds for `Cf/m`, `Cr/m` |
| **Safety** | Output a confidence/validity flag; provide a fallback value (nominal) when the estimator is unreliable |
| **Reproducibility** | Simulator script uses a fixed seed and file-based config; UI results are reproducible from the same files |
| **Maintainability** | Modular code (M1–M12), docstrings and unit tests for the main blocks |
| **Usability** | UI runs on a regular machine without complex installation; README with run instructions for the UI and the simulator script |
| **Traceability** | Each technique has a reference source (paper, standard, open-source code) |
| **Standards** | Reference ISO 4138, ISO 7401, UN R79, ISO 11270 |

---

## 7. Acceptance Criteria

All criteria are checked with files generated by the simulator script, unless real logs with reference data are available. On real logs, a criterion only passes or fails where its metric has the `Reference` tier (Section 3): AC-01, AC-03, AC-04, AC-06 to AC-09 need simulator truth.

| ID | Criterion | How to verify |
| --- | --- | --- |
| AC-01 | Estimated nominal parameters (a) (`Cf0`, `Cr0`, `K_us`, plus `Iz` when not measured) within Section 3 thresholds on ≥ 3 simulated vehicles; measured parameters are not scored | Compare with reference parameters |
| AC-02 | `β` RMSE meets the threshold in step-steer and lane change manoeuvres | Plot + RMSE table |
| AC-03 | With `φ_b` of 3° and measured `a_y` of 0.5 m/s², the estimator separates `φ_b` correctly (error ≤ 0.5°) and does not misreport it as a curve | Scenarios with/without curve on a banked road |
| AC-04 | A `b_r` of 0.3 °/s is estimated correctly after convergence | Inject bias, check |
| AC-05 | Gate closed on straight driving: `Cf/m`, `Cr/m` unchanged for ≥ 60 s of straight driving | Parameter log |
| AC-06 | Gate opens when entering a curve: a 10% `Cf` drop (80 000 → 72 000 N/rad at `m` = 1650 kg), which is `Cf/m` 48.5 → 43.6 N/rad/kg, is detected, σ decreases, converges within the allowed time | `Cf` drift scenario |
| AC-07 | After a mass increase, `Cf/m` and `Cr/m` track the new true ratios within the (c) target and `K_us` stays within its target; `m` itself is not estimated | Load change scenario |
| AC-08 | EPS: `τ_d`, `f_bw`, `T_fric` identified within 10% error; the model reproduces the sine sweep response | Compare prediction vs log |
| AC-09 | Example `1.00 − 0.30 − 0.10 = 0.60 Nm` → hands-on = YES; hands off → NO, no significant false positives | Hands-on/off scenarios |
| AC-10 | Closed loop with driver model + EPS + vehicle runs stably and reproduces driver–controller interaction | Simulator script + tab (e) closed-loop view |
| AC-11 | Estimator runs on an exact 10 ms cycle and reports compute time | Profiling |
| AC-12 | UI shows all 5 features (a)–(e); each sidebar's Run updates only its tabs | Demo |
| AC-13 | All deliverables: 1-page problem statement, comparison table of 3–5 references, technical proposal + ≥ 1 rejected alternative, prototype + plots, risks, repo, 20-minute presentation | Checklist |
| AC-14 | Files from the simulator script load without errors; a missing required column blocks the run; an unknown column shows a warning; metrics without reference show No reference | File tests |
| AC-15 | Upload a measured-parameters file missing a required row (e.g. `lr`) → an error names the missing row, Run is blocked, and no estimate is produced. Repeat for each required row (`m`, `lf`, `lr`, `steering_ratio`) | Upload files with one required row removed at a time |
| AC-16 | A log with the real column names, units and mixed rates loads: internal symbols are in SI on a 100 Hz grid, and `ego` columns contain no `gt` or `_ref` data | Loader tests |
| AC-17 | `_ref` columns are derived from `gt` as in `signal-mapping.md`. An approximate or missing reference never shows Pass or Fail | Loader tests + demo |
| AC-18 | A log without `c0`, `c1` runs (b) with the camera-corrected observer disabled and a notice shown | Demo with the real column set |
| AC-19 | A log without `T_req` runs (d) from Steering motor torque → Steering wheel angle with a notice shown | Demo with the real column set |
| AC-20 | Tabs (a), (c), (d) show predicted vs `gt` output error. Baselines appear only as overlays labelled "ECU baseline, not reference" | Demo |

---

## 8. Risks

| # | Risk | Level | Mitigation |
| --- | --- | --- | --- |
| R1 | **`φ_b`, `β` and `Cf` error cannot be separated** (limited observability). From lateral data alone, `m` and `Cf`, `Cr` cannot be separated either (only ratios such as `Cf/m`) | High | Observability analysis, priors, update only when excitation is sufficient; measured `m`, `lf`, `lr` for (a). Camera `c0/c1` as a constraint only if they become available (R18) |
| R2 | Estimator diverges or drifts on straight driving with poor data | High | Excitation gate, bounded forgetting factor, freeze, clamp parameters |
| R3 | Good results in simulation but not representative of a real vehicle (sim-to-real gap) | High | Use a nonlinear plant (Pacejka + roll) that differs from the estimator model; same file format so real logs can be run without changes |
| R4 | Sensor noise/bias, camera loses lane when a camera is present | Medium | Bias removal using the Standstill flag, observer blend, fall back to nominal |
| R5 | EKF/UKF/MHE compute cost exceeds ECU capability | Medium | Prioritise EKF + RLS; MHE only for comparison; measure runtime |
| R6 | Wrong `T_driver` estimate due to wrong `T_aligning`/`T_fric` → false hands-on | Medium | Careful EPS identification, hysteresis, configurable thresholds |
| R7 | `τ_d` and `δ_rate` restrict controller bandwidth | Medium | Include EPS figures in the recommendations to the controller |
| R8 | Nominal parameters depend on the quality of the manoeuvre tests | Medium | Standardise the test procedure, check data richness; take `m`, `lf`, `lr` from measurement, since manoeuvre data cannot separate `m` from `Cf`, `Cr` |
| R9 | The signal list has arrived, but no real log yet, so the file layout is an assumption; metric thresholds not yet confirmed | Medium | Agree thresholds with the mentor; simulator script with realistic noise and the real column names is the default data source; keep the layout assumption in one module (M12) |
| R10 | Large scope (5 parts) relative to the internship duration | High | Prioritise P0, do (b)+(c) first, (d)+(e) at minimum level, P1/P2 later |
| R11 | Safety/calibration for production (ISO 26262, validation) not addressed | Low–Medium | State clearly as an open question in the report; out of scope for the prototype |
| R12 | Reference data has its own error and time offset (e.g. GNSS/INS `β` error 0.1–0.2°, different sample rate) | Medium | Resample to 10 ms and align on `t`; check the `ego` / `gt` clock offset; report reference accuracy next to each threshold |
| R13 | The simulator script is on the critical path: the UI has no data without it | High | Build the straight and circle scenarios first (Week 1), keep the file format frozen |
| R14 | `m`, `lf`, `lr` not identifiable from lateral data alone: `m` and `Cf`, `Cr` cannot be separated, only ratios such as `Cf/m` are observable | Medium | Chosen design: required measured inputs from scales and axle weighing, not estimated and not scored (FR-A5) |
| R15 | The static `i_s` is an approximation: variable-ratio racks and steering compliance under load can make the effective ratio differ slightly, which would bias the fitted `Cf0`, `Cr0`, `K_us` | Low | A static value is enough for L2 lane keeping, where steering angles are small; warn through the consistency check (FR-A6) |
| R16 | The (e) aligning torque needs the absolute front tyre force, so it uses nominal `m` and can be off by up to the passenger load | Medium | Hysteresis and configurable hands-on thresholds (R6); report the effect in a load change scenario |
| R17 | `Iz/m` and `lf`, `lr` held at nominal are approximations when the load is far from the CoG (e.g. a heavy boot) | Medium | State the assumption (FR-B6); report the effect in a load change scenario |
| R18 | No `c0`, `c1` in the signal list: the camera-corrected observer cannot run, and R1 loses its camera constraint and its Week 2 fallback | High | Ask whether another signal group has them; rely on the observability analysis and priors; disable the observer with a notice (FR-U11) |
| R19 | No `T_req`: controller-interface latency, which the controller most needs (US-06), cannot be identified | High | Report motor torque to angle only and label it so (FR-D3); ask for logs with the request signal; keep `T_req` as an optional column |
| R20 | Tests are robot-driven. The robot forces the handwheel, so Steering torque contains robot torque, the hands-off assumption fails, and the assist motor reacts to the motion instead of causing it. Motor torque → angle may then give biased `J_c`, `τ_d`, `f_bw`, and (e) has no human arm or preview data | High | Validate (d) and (e) methods on simulator data; treat real (d) results as output-error only; ask for hands-off or human-driven logs |
| R21 | The frame of gt signals is unknown: gravity in gt acceleration, measurement point of velocity (`β` at the CoG differs by `r · d / v`), sign conventions | Medium | Keep `a_x`, `a_y` bias as approximate; ask the mentor; check signs on a known manoeuvre |
| R22 | Bank and grade have only approximate references, so AC-03 and the `φ_b` target cannot be confirmed on real data | Medium | Confirm on simulator truth; on real data, show the value without pass or fail |
| R23 | Measured `m`, `lf`, `lr`, `i_s` are not provided, and AC-15 blocks Run (a) without them | High | Ask the mentor for them before the (a) work depends on real data; simulator data supplies them meanwhile |
| R24 | Output error can look good while individual parameters are wrong (errors can cancel), and 50 Hz `T_EPS` limits timing to 20 ms against a `τ_d` target of about 3 ms (10% of 30 ms) | Medium | Report output error as an indirect check; report parameter accuracy only on simulator truth; state the timing limit next to `τ_d` |

### Open questions

- Who decides the exact threshold for each metric (Section 3)?
- The signal list has arrived. When will real logs arrive, and in what layout (one wide CSV per test? time column name? one clock for `ego` and `gt`)?
- What are the target ECU and its compute budget?
- Is `Iz` identifiable from the test manoeuvres on every variant, or must it be measured?
- Confirm with mentor that `m`, `lf`, `lr`, `i_s` are measured inputs, since the brief says the nominal set is identified from test-track manoeuvres.
- What is the default hands-on threshold?
- The brief says "adapt mass". Confirm with mentor that ratio adaptation (`Cf/m`, `Cr/m`, with `m` not estimated online) is acceptable.

From the real signal list (v0.6):

- **`m` observable longitudinally?** With motor torque, brake torque and wheel speeds, `m` may be observable from longitudinal dynamics (gear ratio = motor speed / wheel angular speed; tyre radius = wheel speed / wheel angular speed). Should (c) stay on `Cf/m`, `Cr/m`? No change is made until the mentor answers. Drag, rolling resistance and the accuracy of Road slope would limit this.
- **Camera:** the file's first row says `Motion`. Is this only one group of a longer list, with `c0`, `c1` in another group? If not, the camera-corrected observer stays disabled.
- **`T_req`:** can we get logs with the controller's torque or angle request?
- **Robot-driven tests:** are all logs robot-driven? Are there hands-off or human-driven sections for (d) and (e)? Is the robot's torque in Steering torque? Without a human, `k_arm`, `B_arm`, `τ_arm`, preview and hands-on cannot be validated on real data.
- **gt frame:** does gt acceleration include gravity? Are gt roll and pitch relative to the road or to the horizon? Where is gt velocity measured? What are the sign conventions?
- **Measured parameters:** will measured `m`, `lf`, `lr`, `i_s` be provided? AC-15 blocks Run (a) without them, but the (a) table in `signal-mapping.md` suggests `m` and `i_s` could be estimated instead.
- **gt as an input:** the `signal-mapping.md` tables list gt signals as usable for (a) `Cf0`, `Cr0` and for the (e) driver model. The rule is that estimators read `ego` only. May offline identification use gt?
- **Steering motor torque:** is it at the motor or at the column? Is it scaled by a gear ratio?
- **Steering robot angle:** does it share a zero and a scale with Steering wheel angle? (d) output error assumes it does.
- **Output-error targets:** are ≤ 5% of amplitude for the new metrics acceptable, extending the EPS target?
