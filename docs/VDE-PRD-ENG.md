# PRD: Vehicle Dynamics Parameter Identification & Online State Estimation

**Version:** 0.5 (draft) | **Part of:** Intern Research Programme – L2/L2+ Lateral Feature, Group 2 **Product type:** Simulation prototype (Python/MATLAB) + technical proposal for production ECU

**Changes from 0.4:**
- Part (c) adapts `Cf/m` and `Cr/m` (N/rad/kg) and outputs `K_us`. It does not estimate `m`, `Cf` or `Cr`, because `m` cannot be separated from `Cf`, `Cr` online with the production sensors. See the decision in Section 5, (c).
- AC-06 and AC-07 are redefined on the ratios.
- New R16, R17: limits of holding `m`, `Iz/m`, `lf`, `lr` at nominal online.
- Parameters named only in words now have symbols, defined in `problem-definition.md`: `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `i_s`, `J_c`, `B_c`, `T_fric`, `k_tb`, `τ_d`, `f_bw`, `δ_rate`, `k_arm`, `B_arm`, `τ_arm`. CSV column and row names do not change.

**Changes from 0.3:**
- Steering ratio is now a required measured row. It needs no special sensor: it comes from the steering supplier's data or from turn plates / the wheel-alignment rig every car passes at end of line, and a static value is enough for L2 lane keeping, where steering angles are small. `Iz` is the only optional row.
- New AC-15: a missing required row in the measured file gives an error naming the row, and blocks the run.
- New FR-A6 (P1): optional, unscored steering ratio consistency check from a low-speed circle.
- New R15: variable-ratio racks and steering compliance under load.

**Changes from 0.2:**
- In part (a), `m`, `lf`, `lr` are no longer estimated. They are a required measured upload, an input to the fit, and are never scored. From lateral data alone `m` and `Cf`, `Cr` cannot be separated (only ratios such as `Cf/m` are observable), so they must come from measurement.
- `Iz` and steering ratio are optional measured rows: treated like `m` if present in the measured file, estimated and scored if absent.
- `Cf0`, `Cr0`, `K_us` are always estimated and scored.
- The fixed-priors option is removed.

**Changes from 0.1:**
- The UI no longer simulates. All data enters the UI as uploaded CSV files.
- The nonlinear simulator (M10) becomes a separate script that writes the same file format as a test vehicle: production signals plus reference signals and reference parameters.
- "Ground truth" is renamed "Reference" in the UI and the metrics.
- The UI has one sidebar per workflow: (a) nominal, (d) EPS, and (b)(c)(e) online. Each sidebar has its own Run.
- Optional reference columns and files are added, so accuracy can be scored on real logs as well as simulator output.
- `m`, `lf`, `lr` can be used as fixed priors from axle weighing, and are then not scored.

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
| **Input: production signals** | `δ`, `T_sens`, `a_x`, `a_y`, `r`, 4 wheel speeds → `v`, camera `c0`, `c1`; EPS tests add `T_req` |
| **Input: measured parameters (part (a), required)** | `m`, `lf`, `lr` from scales and axle weighing; `i_s` from supplier data or turn plates / alignment rig; optionally `Iz`. Inputs to the fit, never scored |
| **Input: reference (validation only, optional)** | Reference signals from test-vehicle instruments (`beta_ref`, `bank_ref`, `r_ref`, `T_driver_ref`, …) and reference parameters (inertia rig, EPS bench). Never used by the estimator |
| **Nominal output (offline)** | Estimated `Cf0`, `Cr0`, `K_us` (understeer gradient), plus `Iz` when not measured; EPS parameters |
| **Slow output (online, slow)** | `Cf/m`, `Cr/m`, `K_us` + uncertainty σ |
| **State output (online, \~10 ms)** | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `T_driver`, hands-on flag |

### 1.4 Constraints

- The estimator uses only the sensor set already on the vehicle. Reference data is for scoring only.
- Must run on a production ECU (10 ms cycle, limited compute).
- Update slow parameters only when the data is informative enough (excitation gate).
- The estimator must separate `φ_b`/`θ_g` from `a_y`/`a_x` by itself.

### 1.5 Scope

- **In scope:** 5 parts (a)–(e), a simulator script that generates test data, a UI that loads CSV files and shows results, technical documentation.
- **Out of scope:** path planning (G1), Euro NCAP scenarios (G3), dead reckoning (G4), production code/AUTOSAR, testing on a real vehicle. Real logs are used only if the mentor provides them.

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
- Example: circle log with `δ=28°`, `a_y=2.0`, `v=14` → `K_us ≈ 2.1 °/g`.

**UC-02: Online state estimation**

- In Sidebar O, upload a normal-driving production log and optional reference signals → Run online. Every 10 ms: bias removal → EKF/UKF → `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`.
- Example: t=12.00 s, `a_y=0.50` on a road with 2.9° bank → the estimator returns `φ_b≈2.9°`, `β≈0.1°`.

**UC-03: Slow parameter adaptation**

- Same run as UC-02. Gate opens (`a_y_corr > 1` and `v > 8`) → RLS updates `Cf/m`, `Cr/m` → gate closes → values are held.
- Example: t=20–25 s entering a curve, `Cf/m` drops from 48.5 to 43.6 N/rad/kg, σ drops from 4.8 to 1.8 N/rad/kg. On the highway the values stay unchanged.

**UC-04: EPS identification (offline)**

- In Sidebar D, upload hands-off EPS logs (step, sine sweep, slow ramp of `T_req`) and optional EPS bench reference parameters → Run (d) → column inertia `J_c`, friction `T_fric`, torsion stiffness `k_tb`, latency `τ_d`, bandwidth `f_bw`, rate limit `δ_rate`.

**UC-05: Driver torque and hands-on (online)**

- Same run as UC-02. `T_driver = T_sens − T_EPS − T_aligning`. Above the threshold → hands-on = YES.
- Example: `1.00 − 0.30 − 0.10 = 0.60 Nm` → hands-on.

**UC-06: Closed-loop simulation**

- The simulator script runs driver model + EPS + vehicle (Pacejka + roll + bank) on the same steering column, with injected faults, and writes a closed-loop result file. The UI tab (e) loads and plots it.

**UC-07: Test data generation**

- The simulator script reads a config (vehicle, scenario, faults with injection time, noise, seed) and writes the production log, measured parameters, reference signals and reference parameters files. These files are uploaded to the UI exactly like test-vehicle logs.

---

## 3. Success Metrics

> The thresholds below are **initial proposals**. All errors are measured against reference data: simulator reference by default, test-vehicle reference when available.

| Group | Metric | Proposed target |
| --- | --- | --- |
| Nominal (a) | `m`, `lf`, `lr`, `i_s` | Not applicable (measured input) |
| Nominal (a) | Error of `Iz` vs reference, only when estimated | ≤ 5% |
| Nominal (a) | Error of `Cf0`, `Cr0`, `K_us` | ≤ 10% |
| State (b) | `β` RMSE (moderate manoeuvre, `a_y` ≤ 4 m/s²) | ≤ 0.3° |
| State (b) | Steady-state `φ_b` error | ≤ 0.5° |
| State (b) | `b_r` error after convergence | ≤ 0.1 °/s |
| Slow (c) | `Cf/m`, `Cr/m` error after convergence | ≤ 10% |
| Slow (c) | Convergence time when gate is open | ≤ 10 s |
| Slow (c) | Parameter drift on long straight driving (gate closed) | ≈ 0 (unchanged) |
| EPS (d) | `τ_d` / `f_bw` error | ≤ 10% |
| EPS (d) | Predicted vs actual steering angle error (sine sweep) | ≤ 5% of amplitude |
| Driver (e) | Hands-on detection delay | ≤ 200 ms |
| Driver (e) | False hands-on rate when hands are off the wheel | < 1% of the time |
| System | Compute time per cycle | ≤ 1 ms on target hardware (to be fixed later) |
| Deliverable | All 5 features, demo, repo, 20-minute presentation | 100% |

A metric without reference data is reported as **No reference**, not as pass or fail.

---

## 4. Technical Architecture

### 4.1 Overall flow

```mermaid
flowchart LR
    subgraph DATA[Data sources]
        SIM["Simulator script M10<br/>scenario, faults, noise, seed"]
        VEH["Test vehicle<br/>+ reference instruments"]
    end
    F["CSV files<br/>production + reference"]
    SIM --> F
    VEH --> F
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
    F --> A & D
    F --> B0
    A -->|start values| B1
    D -->|EPS model| B1
    B2 --> C1["L2 lateral controller<br/>hands-on / override"]
    B4 --> C1
```

### 4.2 Modules

| Module | Function | Key technique |
| --- | --- | --- |
| M1 Offline Identifier | Find the nominal set | Least squares, frequency-response fit, ISO 4138/7401, with measured `m`, `lf`, `lr`, `i_s` as fixed inputs |
| M2 Bias Removal | Subtract `b_r`, `b_ax`, `b_ay` | Average at standstill / steady straight driving |
| M3 State Estimator | `β`, `vy`, `φ_b`, `θ_g`, `T_driver` | EKF/UKF on bicycle + roll model |
| M4 Sideslip Observer Blend | Select/blend observers by excitation | Model-based Kalman + kinematic (`a_y − v·r`, camera `c0`, `c1`) |
| M5 Excitation Gate | Decide whether to update parameters | Thresholds on `a_y_corr`, `v`, information richness |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m`, and output `K_us` | RLS with forgetting factor (compare with dual KF / MHE) |
| M7 EPS Model | Model column (`J_c`, `B_c`, `k_tb`), `T_fric`, assist map, `τ_d` | 1–2 mass system, Coulomb/Stribeck friction |
| M8 Driver Model | Simulate the driver | Two-point preview + neuromuscular arm (`k_arm`, `B_arm`, `τ_arm`) |
| M9 Driver Torque Estimator | `T_driver`, hands-on | `T_sens − T_EPS − T_aligning` + threshold/hysteresis |
| M10 Simulator Script | Nonlinear plant and data generator, run outside the UI | Bicycle + Pacejka + roll DoF + banked road + EPS column + driver; fault injection; writes production, reference and closed-loop files |
| M11 UI | Load files, run (a), (d) and online, show results | Per-tab sidebars, estimate vs reference plots and tables |
| M12 Log Loader | Read and check CSV files | Column check, time join on `t`, 10 ms resampling check |

### 4.3 Models & signals

- **Vehicle:** single-track + roll + road bank `φ_b` / grade `θ_g`.
- **Tyre:** Pacejka (plant), linear, in ratio form `Cf/m`, `Cr/m` (estimator).
- **Interface:** CSV, each row is one time record, each column is one signal; 100 Hz (10 ms). Parameter files have one row per parameter.
- **Proposed stack:** Python (NumPy/SciPy, filterpy or custom), Dash for the UI. Consider a code structure that is easy to port to C.

### 4.4 Data files

| File | Used by | Columns | Required |
| --- | --- | --- | --- |
| Nominal production logs (one per manoeuvre: circle, step-steer, sine sweep) | (a) | `t, δ, a_y, r, v` | Yes |
| EPS production logs (step, sine sweep, slow ramp of `T_req`), hands off | (d) | `t, T_req, δ, T_sens, v` | Yes |
| Online production log, normal driving | (b)(c)(e) | `t, δ, T_sens, a_x, a_y, r, v, c0, c1` | Yes |
| Measured parameters | (a) | `parameter, value, source`. Required rows: `m`, `lf`, `lr`, `steering_ratio`. Optional row: `Iz` | Yes |
| Reference signals | (b)(c)(e) | `t` + any of `beta_ref, vy_ref, bank_ref, grade_ref, r_ref, ax_ref, ay_ref, T_driver_ref, hands_on_ref` | No |
| Reference parameters | (a), (d), (c) | `parameter, value, source` (e.g. `Cf0`, `Iz`, `eps_latency_ms`; for (c), `m` with passengers, `Cf`, `Cr`) | No |
| Nominal set / EPS parameters (override) | (b)(c)(e) | `parameter, value` | No |
| Closed-loop result | (e) | `t, T_driver_model, T_EPS, lateral_offset` | No |

Rules:
- Reference signals are joined to the production log on `t`. Bias references for `b_r`, `b_ax`, `b_ay` are computed as `r − r_ref`, `a_x − ax_ref`, `a_y − ay_ref`.
- A missing required column blocks the run. An unknown `_ref` column shows a warning.
- A missing required row in the measured parameters file (`m`, `lf`, `lr` or `steering_ratio`) gives an error naming the row and blocks Run (a). An `Iz` row switches `Iz` from estimated to measured. A measured parameter is not scored, even if the reference parameters file also lists it.
- For (c), reference ratios are computed as `Cf/m` and `Cr/m` from the reference parameters. If `m` or the stiffness is missing, that ratio reports No reference.
- The simulator script writes all files in this format. Its true values appear as reference data.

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
│ File inputs  │                                              │
│ Settings     │  Table: error, convergence time              │
│              │         (Pass / Fail / No reference)         │
│ [ Run ]      │                                              │
└──────────────┴──────────────────────────────────────────────┘
```

#### 4.5.4 Sidebars

| Sidebar | Tabs | Content | Run |
| --- | --- | --- | --- |
| A | (a) | Production logs: Circle, Step-steer, Sine sweep. Measured parameters (required). Reference parameters (optional, for scoring only) | Runs (a) only |
| D | (d) | Production logs (hands off): Step, Sine sweep, Slow ramp. Reference parameters (optional) | Runs (d) only |
| O | (b)(c)(e) | Production log. Reference signals (optional). Reference parameters (optional). Start values status (from (a) / (d) or override files). Thresholds: gate `a_y_corr`, `v`; hands-on threshold and hysteresis | Runs (b), (c), (e) together |

#### 4.5.5 Content of each tab

| Tab | Displays |
| --- | --- |
| (a) Nominal | Nominal table with 8 rows (`m`, `Iz`, `lf`, `lr`, `Cf0`, `Cr0`, `K_us`, `i_s`): reference / estimate / error %. Plot of `a_y` vs `δ` with fit line to obtain `K_us`. Measured rows (`m`, `lf`, `lr`, `i_s`, and `Iz` when in the measured file) show the uploaded value and the status "Measured, not scored", with no reference, error or target |
| (b) State | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`: estimate vs reference vs error |
| (c) Slow | `Cf/m`, `Cr/m` (N/rad/kg) with σ, and `K_us`; `m` is not estimated; gate open/closed regions shaded; shows parameters staying constant on straight driving |
| (d) EPS | Predicted steering angle vs log (sine sweep); table of `τ_d`, `f_bw`, `T_fric`, `δ_rate` |
| (e) Driver | On-vehicle view: `T_driver` estimate vs reference, hands-on flag, components `T_sens`, `T_EPS`, `T_aligning`. Closed-loop view: plots from the uploaded closed-loop result |

#### 4.5.6 Example (AC-03)

1. Simulator script: scenario = straight road, fault = `φ_b` of 3°, default noise → writes production log and reference signals.
2. Tab (b), Sidebar O: upload both files → **Run online**.
3. Measured `a_y` ≈ 0.50 m/s², `φ_b` estimate converges to ≈ 2.9°.
4. The table reports `φ_b` error ≤ 0.5° (green) → pass.

---

## 5. Feature Requirements

Priority: **P0** = mandatory, **P1** = should have, **P2** = if time permits.

### (a) Nominal identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-A1 | Read ISO 4138 circle logs, compute `K_us` from `a_y` vs `δ` | P0 |
| FR-A2 | Read ISO 7401 step-steer / sine-sweep logs, fit the bicycle model | P0 |
| FR-A3 | Output estimated `Cf0`, `Cr0`, `K_us`, plus `Iz` when not measured. `m`, `lf`, `lr`, `i_s` are measured inputs | P0 |
| FR-A4 | Report fit quality (residual, uncertainty) | P1 |
| FR-A5 | Upload a measured parameters file. Required rows: `m`, `lf`, `lr`, `steering_ratio`; optional row: `Iz`. A missing required row gives an error naming the row and blocks the run (AC-15). Measured rows are inputs to the fit and are marked "Measured, not scored" | P0 |
| FR-A6 | Optional, unscored consistency check from a low-speed circle: `δ_steering_wheel / i_s ≈ L / R`, with `R = v / r` and `L = lf + lr`. Warn if the measured `i_s` disagrees by more than a set tolerance. It never changes the measured value | P1 |

### (b) State estimation

| ID | Requirement | P |
| --- | --- | --- |
| FR-B1 | Estimate `β`, `vy` every 10 ms | P0 |
| FR-B2 | Estimate `φ_b` and `θ_g` as slow states | P0 |
| FR-B3 | Estimate `b_r`, `b_ax`, `b_ay`; initialise at standstill/straight driving | P0 |
| FR-B4 | Observer blend: model-based vs kinematic, blended by excitation | P1 |
| FR-B5 | Use camera `c0`, `c1` as a cross-check | P1 |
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
| FR-D2 | Identify from hands-off step, sine sweep and slow ramp of `T_req` | P0 |
| FR-D3 | Output `τ_d`, `f_bw`, `δ_rate` | P0 |
| FR-D4 | Compute aligning torque from the tyre model, closing the loop to the vehicle | P1 |
| FR-D5 | Model the assist map | P1 |

### (e) Driver model

| ID | Requirement | P |
| --- | --- | --- |
| FR-E1 | Preview driver (two-point or optimal preview) in the simulator script | P0 |
| FR-E2 | Arm model: stiffness `k_arm`, damping `B_arm`, reaction delay `τ_arm`, acting on the same column as the EPS | P0 |
| FR-E3 | Online estimation of `T_driver = T_sens − T_EPS − T_aligning` | P0 |
| FR-E4 | Hands-on and override detection (threshold + hysteresis) | P0 |
| FR-E5 | Analyse the effect of driver impedance on the closed loop | P2 |

### Simulator script

| ID | Requirement | P |
| --- | --- | --- |
| FR-S1 | Nonlinear reference vehicle: bicycle + Pacejka + roll DoF + banked road + EPS column + driver | P0 |
| FR-S2 | Fault injection with injection time: `Cf` drift, `m` change, `b_r`, `b_ax`, `b_ay`, `φ_b`, `θ_g`, `T_fric` change, hands-on torque | P0 |
| FR-S3 | Scenarios: circle (ISO 4138), step-steer and sine sweep (ISO 7401), EPS hands-off tests, lane change, long straight, mixed drive (straight → curve → straight) | P0 |
| FR-S4 | Write all files of Section 4.4 in the same format as a test vehicle, with true values as reference data | P0 |
| FR-S5 | Config file and seed; same config and seed give identical files | P0 |
| FR-S6 | Write a closed-loop result file (driver + EPS + vehicle) | P0 |

### UI

| ID | Requirement | P |
| --- | --- | --- |
| FR-U1 | Three sidebars (A, D, O) that switch with the active tab; each has its own Run that updates only its tabs | P0 |
| FR-U2 | File upload for every file in Section 4.4; check columns before running | P0 |
| FR-U3 | Each tab (a)–(e) has an estimate vs reference plot and an error table, coloured by the Section 3 thresholds: Pass / Fail / No reference | P0 |
| FR-U4 | Sidebar O shows where start values come from: from (a)/(d) or override files | P0 |
| FR-U5 | Adjust excitation gate and hands-on thresholds (including hysteresis) | P1 |
| FR-U6 | Export plots and result tables | P1 |
| FR-U7 | 2D top-down vehicle plot (simple animation) | P2 |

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
| **Existing sensors only** | The estimator does not use any signal outside the sensor set (camera, IMU, 4 wheel speeds, `δ`, `T_sens`). Reference data is used only for scoring |
| **Robustness** | Tolerate sensor noise, bias, brief camera signal loss; do not diverge when data is poor |
| **Parameter stability** | No drift on straight driving; upper/lower bounds for `Cf/m`, `Cr/m` |
| **Safety** | Output a confidence/validity flag; provide a fallback value (nominal) when the estimator is unreliable |
| **Reproducibility** | Simulator script uses a fixed seed and file-based config; UI results are reproducible from the same files |
| **Maintainability** | Modular code (M1–M12), docstrings and unit tests for the main blocks |
| **Usability** | UI runs on a regular machine without complex installation; README with run instructions for the UI and the simulator script |
| **Traceability** | Each technique has a reference source (paper, standard, open-source code) |
| **Standards** | Reference ISO 4138, ISO 7401, UN R79, ISO 11270 |

---

## 7. Acceptance Criteria

All criteria are checked with files generated by the simulator script, unless real logs with reference data are available.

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
| AC-14 | Files from the simulator script load without errors; a missing required column blocks the run; an unknown `_ref` column shows a warning; metrics without reference show No reference | File tests |
| AC-15 | Upload a measured-parameters file missing a required row (e.g. `lr`) → an error names the missing row, Run is blocked, and no estimate is produced. Repeat for each required row (`m`, `lf`, `lr`, `steering_ratio`) | Upload files with one required row removed at a time |

---

## 8. Risks

| # | Risk | Level | Mitigation |
| --- | --- | --- | --- |
| R1 | **`φ_b`, `β` and `Cf` error cannot be separated** (limited observability). From lateral data alone, `m` and `Cf`, `Cr` cannot be separated either (only ratios such as `Cf/m`) | High | Observability analysis, use camera `c0/c1` as a constraint, priors, update only when excitation is sufficient; measured `m`, `lf`, `lr` for (a) |
| R2 | Estimator diverges or drifts on straight driving with poor data | High | Excitation gate, bounded forgetting factor, freeze, clamp parameters |
| R3 | Good results in simulation but not representative of a real vehicle (sim-to-real gap) | High | Use a nonlinear plant (Pacejka + roll) that differs from the estimator model; same file format so real logs can be run without changes |
| R4 | Sensor noise/bias, camera loses lane | Medium | Bias removal, observer blend, fall back to nominal |
| R5 | EKF/UKF/MHE compute cost exceeds ECU capability | Medium | Prioritise EKF + RLS; MHE only for comparison; measure runtime |
| R6 | Wrong `T_driver` estimate due to wrong `T_aligning`/`T_fric` → false hands-on | Medium | Careful EPS identification, hysteresis, configurable thresholds |
| R7 | `τ_d` and `δ_rate` restrict controller bandwidth | Medium | Include EPS figures in the recommendations to the controller |
| R8 | Nominal parameters depend on the quality of the manoeuvre tests | Medium | Standardise the test procedure, check data richness; take `m`, `lf`, `lr` from measurement, since manoeuvre data cannot separate `m` from `Cf`, `Cr` |
| R9 | Lack of real data; metric thresholds not yet confirmed | Medium | Agree thresholds with the mentor; simulator script with realistic noise is the default data source |
| R10 | Large scope (5 parts) relative to the internship duration | High | Prioritise P0, do (b)+(c) first, (d)+(e) at minimum level, P1/P2 later |
| R11 | Safety/calibration for production (ISO 26262, validation) not addressed | Low–Medium | State clearly as an open question in the report; out of scope for the prototype |
| R12 | Reference data has its own error and time offset (e.g. GNSS/INS `β` error 0.1–0.2°, different sample rate) | Medium | Resample to 10 ms and align on `t`; report reference accuracy next to each threshold |
| R13 | The simulator script is on the critical path: the UI has no data without it | High | Build the straight and circle scenarios first (Week 1), keep the file format frozen |
| R14 | `m`, `lf`, `lr` not identifiable from lateral data alone: `m` and `Cf`, `Cr` cannot be separated, only ratios such as `Cf/m` are observable | Medium | Chosen design: required measured inputs from scales and axle weighing, not estimated and not scored (FR-A5) |
| R15 | The static `i_s` is an approximation: variable-ratio racks and steering compliance under load can make the effective ratio differ slightly, which would bias the fitted `Cf0`, `Cr0`, `K_us` | Low | A static value is enough for L2 lane keeping, where steering angles are small; warn through the consistency check (FR-A6) |
| R16 | The (e) aligning torque needs the absolute front tyre force, so it uses nominal `m` and can be off by up to the passenger load | Medium | Hysteresis and configurable hands-on thresholds (R6); report the effect in a load change scenario |
| R17 | `Iz/m` and `lf`, `lr` held at nominal are approximations when the load is far from the CoG (e.g. a heavy boot) | Medium | State the assumption (FR-B6); report the effect in a load change scenario |

### Open questions

- Who decides the exact threshold for each metric (Section 3)?
- Are real logs with reference data available for validation, or only synthetic data?
- What are the target ECU and its compute budget?
- Is `Iz` identifiable from the test manoeuvres on every variant, or must it be measured?
- Confirm with mentor that `m`, `lf`, `lr`, `i_s` are measured inputs, since the brief says the nominal set is identified from test-track manoeuvres.
- What is the default hands-on threshold?
- The brief says "adapt mass". Confirm with mentor that ratio adaptation (`Cf/m`, `Cr/m`, with `m` not estimated online) is acceptable.
