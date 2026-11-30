# PRD: Vehicle Dynamics Estimation

**Version:** 0.7 (draft) · **Programme:** Intern Research, L2/L2+ Lateral Feature, Group 2 · **Deliverable:** Python prototype + proposal for a production ECU

History: [VDE-PRD-changelog.md](VDE-PRD-changelog.md) · Signals: [signal-mapping.md](signal-mapping.md)

---

## 1. Problem

### 1.1 Why

A lane-keeping controller (LKA/LCA) needs to know how the car behaves: its mass, tyre grip, steering ratio and so on. Many of these are not on the datasheet, and some change while driving (tyres wear, passengers get in).

It also needs things no sensor measures: how much the car slides sideways (`β`, `vy`), how tilted the road is (bank `φ_b`, grade `θ_g`), how far off each sensor reads (biases `b_r`, `b_ax`, `b_ay`), and how hard the driver is turning the wheel (`T_driver`).

Wrong values make lane centring wobble or lag.

### 1.2 Goal

Estimate these values **using only the car's existing sensors**: base values once per car model, then keep them updated for the car's life.

### 1.3 Inputs and outputs

| | Content |
| --- | --- |
| **Car sensors (`ego` log)** | Steering angle, steering speed, steering torque, motor torque, accelerations, yaw rate, speed, wheel speeds, standstill, road slope |
| **Not in current data (optional)** | Camera lane signals `c0`, `c1`; controller torque request `T_req` |
| **Measured by hand (required for (a))** | Mass `m`, axle distances `lf`, `lr`, steering ratio `i_s`; optionally yaw inertia `Iz`. Never scored |
| **Reference (scoring only)** | `gt` log from test instruments; simulator truth files |
| **Offline output** | Base tyre grip `Cf0`, `Cr0`, understeer `K_us`, `Iz` if not measured, EPS parameters |
| **Slow online output** | Tyre grip per kg `Cf/m`, `Cr/m`, `K_us`, with uncertainty |
| **Fast online output (10 ms)** | `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `T_driver`, hands-on flag |

### 1.4 Constraints

- Estimators read the `ego` log only. `gt` and references are for scoring.
- Must fit a production ECU: 10 ms cycle, little compute.
- Slow parameters update only when the data is informative.
- The estimator must tell road tilt apart from real cornering by itself.

### 1.5 Scope

- **In:** features (a)–(e), simulator, UI, technical docs.
- **Out:** path planning, Euro NCAP, dead reckoning, production/AUTOSAR code, real-vehicle testing, target/collision signals.

---

## 2. Users and use cases

### 2.1 Personas

- **Controller engineer:** needs slide and tyre grip to tune lane keeping.
- **Calibration engineer:** runs track tests, needs the base values.
- **Function/safety engineer:** needs hands-on detection and a confidence flag.
- **Simulation engineer:** needs driver and EPS models to make test data.

### 2.2 User stories

| ID | As a… | I want… | So that… |
| --- | --- | --- | --- |
| US-01 | Calibration engineer | base values from standard track tests | I don't measure each one by hand |
| US-02 | Controller engineer | `β`, `vy` every 10 ms | the controller can correct for slide |
| US-03 | Controller engineer | road tilt separate from cornering | a banked road isn't mistaken for a curve |
| US-04 | Controller engineer | tyre grip to update when data is good | control adapts to tyres and load |
| US-05 | Controller engineer | parameters to freeze on straight roads | poor data causes no drift |
| US-06 | Controller engineer | the steering actuator's delay and limits | I don't ask for more than it can do |
| US-07 | Function engineer | driver torque and hands-on state | I can tell driver input from disturbance |
| US-08 | Simulation engineer | a driver model on the same steering column | I can tune in closed loop |
| US-09 | Reviewer | estimate vs reference with pass/fail | I can judge results quickly |
| US-10 | Simulation engineer | logs in the test-vehicle format | the same UI works on both |

### 2.3 Use cases

- **UC-01 Nominal (offline):** upload circle, step-steer and sine-sweep logs plus measured parameters → Run (a) → base values + fit report. With no reference values, check by comparing the model's predicted motion with `gt`.
- **UC-02 State (online):** upload a normal-driving log → Run online → every 10 ms: remove sensor errors, then estimate slide, road tilt and biases.
- **UC-03 Slow adaptation:** same run. When cornering is strong enough, the gate opens and tyre grip updates; otherwise values are held.
- **UC-04 EPS (offline):** upload step, sine-sweep and slow-ramp logs → Run (d) → column parameters, delay, bandwidth, rate limit. Without `T_req`, identify from motor torque to steering angle and show a notice.
- **UC-05 Driver (online):** same run as UC-02. Driver torque = measured steering torque minus motor and tyre torque. Above a threshold → hands-on.
- **UC-06 Closed loop:** the simulator runs driver + EPS + car together and writes a result file; tab (e) plots it.
- **UC-07 Test data:** the simulator reads a config and writes `ego` and `gt` logs with real names, units and rates, plus truth files.

---

## 3. Success metrics

Targets are first proposals. Each metric has a reference tier:

| Tier | Meaning | UI shows |
| --- | --- | --- |
| `Reference` | Direct `gt` signal or simulator truth | Pass / Fail |
| `Approximate reference` | `gt` signal mixed with another effect | Value only |
| `No reference` | Nothing to compare with | Estimate only |

On simulator data every metric is `Reference`. The last column is the tier on current real data.

| Group | Metric | Target | Tier on real data |
| --- | --- | --- | --- |
| (a) | `m`, `lf`, `lr`, `i_s` | Measured, not scored | — |
| (a) | `Iz` error (only if estimated) | ≤ 5% | No reference |
| (a) | `Cf0`, `Cr0`, `K_us` error | ≤ 10% | No reference |
| (a) | Predicted yaw rate, `vy` vs `gt` | ≤ 5% of amplitude | Reference |
| (a) | Predicted `a_y` vs `gt` | ≤ 5% of amplitude | Approximate |
| (b) | `β` error (moderate cornering) | ≤ 0.3° | Reference |
| (b) | Lateral velocity `v_y` error | ≤ 0.05 m/s | Reference |
| (b) | Bank `φ_b` error | ≤ 1.0° | Approximate |
| (b) | Grade `θ_g` error | ≤ 0.2° | Approximate |
| (b) | Yaw-rate bias `b_r` error | ≤ 0.1 °/s | Reference |
| (b) | Acceleration biases `b_ax` / `b_ay` | ≤ 0.05 / 0.15 m/s² | Approximate |
| (c) | `Cf/m`, `Cr/m` error | ≤ 10% | No reference |
| (c) | Predicted yaw rate, `vy` vs `gt` (gate open) | ≤ 5% of amplitude | Reference |
| (c) | Predicted `a_y` vs `gt` (gate open) | ≤ 5% of amplitude | Approximate |
| (c) | Time to converge | ≤ 10 s | — |
| (c) | Drift on a long straight | ≈ 0 | — |
| (d) | Delay `τ_d`, bandwidth `f_bw` error | ≤ 10% | No reference |
| (d) | `k_tb` / `B_c` / `J_c` error | ≤ 5% / 10% / 15% | No reference |
| (d) | Predicted vs robot steering angle | ≤ 5% of amplitude | Reference |
| (e) | `T_driver` vs ECU driver torque | Report only | ECU baseline |
| (e) | Hands-on detection delay | ≤ 200 ms | No reference |
| (e) | False hands-on rate | < 1% of time | No reference |
| System | Compute per cycle | ≤ 1 ms (target TBD) | — |
| Deliverable | 5 features, demo, repo, 20-min talk | 100% | — |

A good predicted-motion match doesn't prove each parameter is right: errors can cancel (R24).

---

## 4. Technical design

### 4.1 Flow

```mermaid
flowchart LR
    SRC["Simulator or test vehicle"] --> EGO["ego log"]
    SRC --> GT["gt log"]
    EGO --> L1["M12 Log Loader"]
    GT --> L2["M12 Log Loader"]

    subgraph OFF[Offline, once per car model]
        A["(a) Nominal"]
        D["(d) EPS"]
    end

    subgraph ON[Online, every 10 ms]
        B0["0. Remove sensor bias"] --> B["(b) Estimate state"]
        B --> G{"(c) Data rich enough?"}
        G -- yes --> U["Update tyre grip"]
        G -- no --> F["Hold values"]
        B --> E["(e) Driver torque → hands-on"]
    end

    L1 --> OFF
    L1 --> ON
    A -->|start values| B
    D -->|EPS model| B
    D -->|EPS model| E
    ON --> CTRL["Lane-keeping controller"]
    L2 -->|references| S["Scoring"]
    OFF -.-> S
    ON -.-> S
```

### 4.2 Modules

| Module | Job | Approach |
| --- | --- | --- |
| M1 Offline Identifier | Base values | Fit a vehicle model to standard track tests (ISO 4138/7401) |
| M2 Bias Removal | Starting sensor errors | Average while standing still or driving straight |
| M3 State Estimator | Slide, road tilt, sensor errors | Kalman filter on a vehicle model |
| M4 Observer Blend | Mix estimators by situation | Model-based + kinematic; camera only if available |
| M5 Excitation Gate | Is data rich enough? | Thresholds on corrected lateral acceleration and speed |
| M6 Slow Param Adapter | Update `Cf/m`, `Cr/m` | Recursive least squares with forgetting |
| M7 EPS Model | Steering column behaviour | Mass + damping + spring + friction model |
| M8 Driver Model | Simulated driver (simulation only) | Looks ahead at two points; arm as spring + damper |
| M9 Driver Torque Estimator | Driver torque, hands-on | Torque balance + threshold with hysteresis |
| M10 Simulator | Make test data | Nonlinear vehicle + tyres + roll + bank + EPS + driver; fault injection |
| M11 UI | Load files, run, show results | Dash web app |
| M12 Log Loader | Read and clean logs | Check columns, rename, SI units, 100 Hz, join `ego` + `gt`, make references |

### 4.3 Models and signals

- Vehicle: single-track model with roll, road bank and grade.
- Tyres: nonlinear (Pacejka) in the simulator; linear in the estimators.
- Files: CSV, one row per time step. Raw logs mix 25/50/100 Hz; after M12 everything is SI at 100 Hz.
- Logs carry the steering-wheel angle; models divide by the steering ratio to get the road-wheel angle.
- Stack: Python (NumPy/SciPy) and Dash. Keep code easy to port to C.

### 4.4 Data files

Per test: one `ego` CSV and one optional `gt` CSV, with time column `t` in seconds.

| File | Used by | Required |
| --- | --- | --- |
| Nominal logs: circle, step-steer, sine sweep | (a) | Yes |
| EPS logs: step, sine sweep, slow ramp | (d) | Yes |
| Online log | (b)(c)(e) | Yes |
| `gt` log, one per `ego` log | Scoring | No |
| Measured parameters (`m`, `lf`, `lr`, `steering_ratio`, optional `Iz`) | (a) | Yes |
| Simulator truth signals | Scoring (b)(c)(e) | No, simulator only |
| Reference parameters | Scoring (a)(c)(d) | No, simulator only |
| Nominal / EPS parameter override | (b)(c)(e) | No |
| Closed-loop result | (e) | No |

Rules:

- M12 cleans every log first. Estimators get `ego`; scoring gets `gt`.
- No `gt` log → the run still works; every row shows `No reference`.
- A simulator truth column replaces the one derived from `gt` and counts as `Reference`.
- Missing required column → run blocked. Unknown column → warning.
- Missing camera or `T_req` → notice, not an error.
- Missing measured row → error naming it, Run (a) blocked.
- The simulator writes the same format. Its true values go only in truth files.

### 4.5 UI

- Local Dash web app. No simulation inside the UI: data comes from uploaded files. No 3D graphics.
- Five tabs: (a) Nominal, (b) State, (c) Slow, (d) EPS, (e) Driver.
- Three sidebars, each with its own Run:

| Sidebar | Tabs | Uploads |
| --- | --- | --- |
| A | (a) | Circle, step-steer, sine-sweep logs (+ optional `gt`), measured parameters, optional reference |
| D | (d) | Step, sine-sweep, slow-ramp logs (+ optional `gt`), optional reference |
| O | (b)(c)(e) | Online log, optional `gt`/truth/reference, start values, thresholds |

Run (a) and (d) first; their results become the start values for Sidebar O. Otherwise upload override files.

Each tab shows estimate vs reference plots, a predicted-vs-`gt` panel, and a table with error and tier. ECU signals (road slope, driver steering torque) appear only as overlays labelled "ECU baseline, not reference".

---

## 5. Feature requirements

**P0** = must, **P1** = should, **P2** = if time permits.

### (a) Nominal identification

| ID | Requirement | P |
| --- | --- | --- |
| FR-A1 | Get understeer `K_us` from ISO 4138 circle logs | P0 |
| FR-A2 | Fit the vehicle model to ISO 7401 step-steer / sine-sweep logs | P0 |
| FR-A3 | Output `Cf0`, `Cr0`, `K_us`, and `Iz` if not measured | P0 |
| FR-A4 | Report fit quality and uncertainty | P1 |
| FR-A5 | Upload measured parameters. Missing row → error naming it, run blocked (AC-15). Shown as "Measured, not scored" | P0 |
| FR-A6 | Optional check of steering ratio from a slow circle. Warns only, never changes the measured value | P1 |

### (b) State estimation

| ID | Requirement | P |
| --- | --- | --- |
| FR-B1 | Estimate `β`, `vy` every 10 ms | P0 |
| FR-B2 | Estimate bank and grade as slow states | P0 |
| FR-B3 | Estimate sensor biases; start them while standing still or driving straight | P0 |
| FR-B4 | Blend model-based and kinematic estimators; camera only if `c0`, `c1` exist | P1 |
| FR-B5 | Use camera as a cross-check when present | P1 |
| FR-B6 | Write down what can and cannot be told apart (bank vs slide vs grip; mass vs grip) | P0 |

### (c) Slow parameter adaptation

**Decision: (c) estimates tyre grip per kg (`Cf/m`, `Cr/m`), not mass or grip alone.** While driving, the sensors can't tell "heavier car" from "grippier tyres" — only their ratio shows. The controller only needs the ratio, so nothing is lost. Start values come from (a). Limits: R16, R17.

| ID | Requirement | P |
| --- | --- | --- |
| FR-C1 | Excitation gate: update only in real cornering above a minimum speed (configurable) | P0 |
| FR-C2 | Recursive least squares with forgetting for `Cf/m`, `Cr/m` | P0 |
| FR-C3 | Freeze parameters when the gate is closed | P0 |
| FR-C4 | Correct lateral acceleration and yaw rate for bank and biases first | P0 |
| FR-C5 | Output uncertainty for `Cf/m`, `Cr/m` | P1 |
| FR-C6 | Compare with at least one alternative method and say why it was rejected | P0 |

### (d) EPS model

| ID | Requirement | P |
| --- | --- | --- |
| FR-D1 | Column model; identify inertia `J_c`, damping `B_c`, stiffness `k_tb`, friction `T_fric` | P0 |
| FR-D2 | Identify from step, sine sweep, slow ramp. Input: `T_req` if present, else motor torque | P0 |
| FR-D3 | Output delay `τ_d`, bandwidth `f_bw`, rate limit `δ_rate`. Without `T_req`, label the delay as motor-to-angle only | P0 |
| FR-D4 | Tyre aligning torque from the tyre model | P1 |
| FR-D5 | Model the assist map | P1 |

### (e) Driver

| ID | Requirement | P |
| --- | --- | --- |
| FR-E1 | Preview driver model in the simulator. Parameters from config, not learned from logs | P0 |
| FR-E2 | Arm model (stiffness, damping, lag) on the same column as the EPS | P0 |
| FR-E3 | Online driver torque from steering torque, motor torque and tyre torque. The ECU's own driver torque is not an input | P0 |
| FR-E4 | Hands-on / override detection with threshold + hysteresis | P0 |
| FR-E5 | Study how the driver's arms affect the closed loop | P2 |

### Simulator

| ID | Requirement | P |
| --- | --- | --- |
| FR-S1 | Nonlinear vehicle with tyres, roll, bank, EPS, driver | P0 |
| FR-S2 | Timed faults: grip drop, mass change, sensor biases, bank, grade, friction change, driver torque | P0 |
| FR-S3 | Scenarios: circle, step-steer, sine sweep, EPS hands-off, lane change, long straight, mixed | P0 |
| FR-S4 | Write all section 4.4 files; true values only in truth files | P0 |
| FR-S5 | Config file + seed; same inputs → identical files | P0 |
| FR-S6 | Write a closed-loop result file | P0 |
| FR-S7 | Real signal names, units, rates; separate `ego` and `gt`. Camera and `T_req` only if asked | P0 |

### UI

| ID | Requirement | P |
| --- | --- | --- |
| FR-U1 | Three sidebars (A, D, O); each Run updates only its tabs | P0 |
| FR-U2 | Upload every section 4.4 file; check columns before running | P0 |
| FR-U3 | Plots and error table per tab. Pass/Fail only for `Reference` rows | P0 |
| FR-U4 | Sidebar O shows where start values come from | P0 |
| FR-U5 | Adjustable gate and hands-on thresholds | P1 |
| FR-U6 | Export plots and tables | P1 |
| FR-U7 | Top-down car plot | P2 |
| FR-U8 | Run M12 on upload; estimators read `ego` only | P0 |
| FR-U9 | Predicted-vs-`gt` panel in (a), (c), (d) | P0 |
| FR-U10 | ECU signals only as labelled overlays, never scored | P0 |
| FR-U11 | (b) without camera: disable that estimator, show notice | P0 |
| FR-U12 | (d) without `T_req`: use motor torque, show that controller delay can't be identified | P0 |

### Report

| ID | Requirement | P |
| --- | --- | --- |
| FR-R1 | Recommend models for the L2 lateral feature | P0 |

---

## 6. Non-functional requirements

| Group | Requirement |
| --- | --- |
| Real-time | Exact 10 ms cycle, no memory allocation in the main loop |
| Compute | Small matrices; measure runtime |
| Sensors | Estimators read `ego` only |
| Robustness | Handle noise, bias and bad data without diverging |
| Stability | No drift on straights; bounded parameters |
| Safety | Output a validity flag; fall back to base values when unsure |
| Reproducible | Fixed seed, file config; same files → same results |
| Maintainable | Modular code (M1–M12), docstrings, tests |
| Usable | Runs on a normal laptop; README for UI and simulator |
| Traceable | Each technique cites a source |
| Standards | ISO 4138, ISO 7401, UN R79, ISO 11270 |

---

## 7. Acceptance criteria

Checked on simulator data unless real logs with references exist.

| ID | Criterion |
| --- | --- |
| AC-01 | (a) base values within targets on ≥ 3 simulated vehicles |
| AC-02 | `β` meets target in step-steer and lane change |
| AC-03 | 3° banked road is estimated within 1.0° and not mistaken for a curve |
| AC-04 | Injected yaw-rate bias of 0.3 °/s is found |
| AC-05 | Gate closed: `Cf/m`, `Cr/m` unchanged for ≥ 60 s of straight driving |
| AC-06 | 10% front grip drop is detected in a curve; uncertainty falls; converges in time |
| AC-07 | After adding load, `Cf/m`, `Cr/m`, `K_us` track within targets |
| AC-08 | EPS delay, bandwidth, friction within 10%; model reproduces the sine sweep |
| AC-09 | Hands-on detected when held; no notable false alarms when hands off |
| AC-10 | Driver + EPS + car closed loop is stable |
| AC-11 | 10 ms cycle met; compute time reported |
| AC-12 | UI shows (a)–(e); each Run updates only its tabs |
| AC-13 | Deliverables: problem statement, 3–5 reference comparison, proposal with ≥ 1 rejected alternative, prototype, plots, risks, repo, 20-min talk |
| AC-14 | Missing required column blocks; unknown warns; missing `gt` runs with `No reference` |
| AC-15 | Missing measured row → error naming it, Run blocked |
| AC-16 | Mixed-rate `ego` + `gt` logs load onto one 100 Hz SI grid; estimators never see `gt` |
| AC-17 | References made as in `signal-mapping.md`; approximate ones never show Pass/Fail |
| AC-18 | No camera: (b) still runs, with a notice |
| AC-19 | No `T_req`: (d) still runs from motor torque, with a notice |
| AC-20 | (a), (c), (d) show predicted vs `gt`; ECU signals only as overlays |

---

## 8. Risks

| # | Risk | Level | Mitigation |
| --- | --- | --- | --- |
| R1 | Bank, slide and grip errors look alike; mass and grip look alike | High | Analysis, priors, gate, measured mass |
| R2 | Estimator drifts or diverges on poor data | High | Gate, freeze, limits |
| R3 | Works in simulation, not on a real car | High | Simulator differs from estimator model; same file format |
| R4 | Sensor noise and bias | Medium | Bias removal, blending, fallback |
| R5 | Too much compute for the ECU | Medium | Prefer simple filters; measure runtime |
| R6 | Wrong EPS model → false hands-on | Medium | Careful EPS fit, hysteresis |
| R7 | Actuator delay limits the controller | Medium | Report EPS limits |
| R8 | Base values depend on test quality | Medium | Standard procedures, measured mass |
| R9 | No real log yet; thresholds unconfirmed | Medium | Agree with mentor; simulator defaults |
| R10 | Scope too big for the internship | High | P0 first; (b)+(c) before (d)+(e) |
| R11 | Production safety (ISO 26262) not covered | Low–Med | Out of scope; noted in report |
| R12 | Reference has its own error and clock offset | Medium | Align on time; report reference accuracy |
| R13 | UI has no data without the simulator | High | Build straight + circle first |
| R14 | Mass and axle positions can't be found from lateral data | Medium | Measured inputs (FR-A5) |
| R15 | Fixed steering ratio ignores variable racks | Low | Fine for small angles; FR-A6 check |
| R16 | (e) uses base mass, off by passenger load | Medium | Hysteresis; report in load scenario |
| R17 | Inertia and axle positions held at base values | Medium | State the assumption |
| R18 | No camera in current data | High | Ask for it; notice in UI |
| R19 | No `T_req`: controller delay can't be identified | High | Report motor-to-angle delay instead |
| R20 | Logs are robot-driven: no hands-off or human data | High | Validate (d), (e) on simulator |
| R21 | `gt` frame unclear (gravity, signs, measuring point) | Medium | Treat acceleration references as approximate; ask mentor |
| R22 | Bank/grade references only approximate on real data | Medium | Confirm AC-03 on simulator |
| R23 | Measured parameters not provided | High | Ask early; simulator supplies them |
| R24 | Good predicted motion can hide wrong parameters; 50 Hz torque limits timing accuracy | Medium | Score parameters on simulator only |

### Open questions

- Who sets the metric targets?
- When do real logs arrive, and in what layout? Do `ego` and `gt` share a clock?
- Target ECU and compute budget? Default hands-on threshold?
- Are measured `m`, `lf`, `lr`, `i_s` acceptable, given the brief says "identified from manoeuvres"?
- The brief says "adapt mass". Is adapting `Cf/m`, `Cr/m` acceptable?
- Could mass be found from longitudinal signals (motor torque, brakes, wheel speeds)?
- Are camera signals or `T_req` available in another log?
- Are all logs robot-driven? Any hands-off or human sections?
- `gt` frame: gravity included? Roll/pitch relative to road or horizon? Signs?
- May offline identification read `gt`?
- Is motor torque measured at the motor or the column?
- Do robot angle and steering angle share zero and scale?
