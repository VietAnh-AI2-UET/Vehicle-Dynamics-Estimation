# Problem Definition

## Background

- Lateral control (lane keeping / lane centering) is a model-based vehicle control function.
- The model needs many parameters, but **not all of them can be measured directly**: half are not on any datasheet, some change while driving, and `β` (sideslip) is not measured by any sensor.
- Wrong parameters make lateral control **oscillate or lag**.
- We need to **BUILD A SYSTEM** that computes the parameters that sensors cannot measure, right after the vehicle leaves the factory and throughout its operation. These quantities must be **computed from the available sensors.**

---

## Known (measured) quantities

| Symbol | Quantity | Unit |
| --- | --- | --- |
| `δ` | Steering angle | ° |
| `a_y` | Lateral acceleration | m/s² |
| `r` | Yaw rate (rotation rate about the vertical axis) | °/s |
| `v` | Vehicle speed | m/s |

## 3 groups of parameters to compute

| Group | Includes | How to compute |
| --- | --- | --- |
| **Nominal** (offline) | `m`, `Iz`, `lf`, `lr`, `Cf0`, `Cr0`, `i_s` (steering ratio), EPS parameters | Once, on a test track (ISO 4138, ISO 7401) |
| **Slow parameters** | `Cf/m`, `Cr/m`, `K_us` (understeer gradient). Note: `m` is not estimated online | Online, updated slowly, **only when the data is informative enough** |
| **State parameters** | `β`, `vy`, `φ_b` (bank), `θ_g` (grade), `b_r`, `b_ax`, `b_ay` (sensor biases), `T_driver` | Online, continuously (~every 10 ms) |
- **Nominal parameters:** characteristic quantities of the vehicle as manufactured; computed only once.
- **Slow parameters:** describe the current physical condition of the vehicle (current center of gravity, tyre stiffness / wear, etc.). They do change while driving, but not continuously every millisecond. They change with tyres, load, road surface, and number of passengers.
- **State parameters:** describe the current motion state of the vehicle. They tell which direction the vehicle is moving, how fast, and change continuously, every millisecond.
- *Example (slow parameter):* when 4 people get into the car, `m` increases, so `Cf/m` and `Cr/m` change. The estimator adjusts these ratios gradually instead of keeping the offline values; it does not estimate `m`.
- *Example (state parameter):* the vehicle starts entering a curve; the yaw rate sensor reads `r`, updated every 10 ms, together with `ay` and `v`. The estimator uses these values and the model to continuously recompute `vy`.

---

| Symbol / term | Meaning |
| --- | --- |
| `β` (sideslip) | Lateral slip angle of the vehicle; the deviation of the direction of motion from the vehicle's longitudinal axis. |
| `v_y` (lateral velocity) | Vehicle velocity in the lateral direction. |
| `δ` (steering angle) | Steering angle. |
| `T_sens` (torque sensor) | Torque measured by the sensor in the steering system. |
| `a_x`, `a_y` | Longitudinal (`a_x`) and lateral (`a_y`) acceleration of the vehicle. |
| `r` (yaw rate) | Rotation rate of the vehicle about the vertical axis. |
| `v` (velocity) | Vehicle speed, estimated from the rotation speed of the four wheels. |
| `c_0`, `c_1` | Coefficients describing the lane shape, obtained from the camera. |
| `m` (mass) | Vehicle mass; changes with passengers or load. |
| `I_z` (yaw inertia) | Moment of inertia of the vehicle about the vertical axis. |
| `l_f`, `l_r` (CoG position) | Distance from the center of gravity to the front axle (`l_f`) and to the rear axle (`l_r`). |
| `C_f0`, `C_r0` | Front and rear tyre cornering stiffness at nominal values, identified offline. |
| `C_f`, `C_r` | Actual front and rear tyre cornering stiffness. |
| `i_s` (steering ratio) | Gear ratio of the steering system. |
| EPS parameters | Parameters of the electric power steering system: the symbols below, plus the assist map (a lookup table, so it has no single symbol). |
| `J_c` (column inertia) | Rotational inertia of the steering column. |
| `B_c` (column damping) | Viscous damping of the steering column. |
| `T_fric` (Coulomb friction) | Coulomb friction torque in the column, in Nm. Not a friction coefficient `μ`. |
| `k_tb` (torsion bar stiffness) | Stiffness of the torsion bar. The subscript avoids confusion with the motor torque constant `k_t`. |
| `τ_d` (actuator latency) | Dead time between a torque command and the first steering response. |
| `f_bw` (bandwidth) | Frequency, in Hz, up to which the EPS follows a command. |
| `δ_rate` (rate limit) | Maximum rate of change of the steering angle `δ`, in °/s. Not a maximum angle. |
| `k_arm`, `B_arm`, `τ_arm` | Driver arm stiffness, damping, and reaction delay. |
| `K_us` (understeer gradient) | Understeer coefficient; describes how the vehicle responds to steering input in a curve. |
| `φ_b` (bank) | Lateral (sideways) tilt of the road surface. Separate from the vehicle's own roll angle. |
| `θ_g` (grade) | Longitudinal slope of the road, uphill or downhill, as an angle. Separate from the vehicle's own pitch angle. |
| `b_r`, `b_ax`, `b_ay` (bias) | Offset (bias) of the yaw rate sensor and the acceleration sensors. |
| `T_driver` | Torque applied by the driver to the steering wheel; used to distinguish deliberate driver input from disturbance. |

---

# Tasks

## 5 work items (a)–(e): the requirements the delivered system must fulfill

- **(a)** Find the nominal parameter set from test-track maneuver.
- **(b)** Estimate online the unmeasured state parameters: `β`, `vy`, `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`.
- **(c)** Adapt the slow parameters from normal-driving data, and detect when the data is not informative enough to update. The estimator must separate `φ_b` and `θ_g` from `ay` and `ax` by itself.
- **(d)** Model and identify the EPS: from the torque/angle command to the actual road-wheel angle, including column inertia `J_c`, friction `T_fric`, assist map, aligning torque `T_aligning`, and latency `τ_d`.
- **(e)** Model the driver (for closed-loop simulation) and estimate `T_driver` and hands-on state online, so the controller can distinguish the driver from disturbance.

## Expected deliverables

- A system with a **simulation interface** covering the 5 features above
- Problem Statement
- The techniques used in the system (with paper references)

---

## Operation flow of the proposed system

```mermaid
flowchart LR
    subgraph OFF[Offline - test track, once]
        O1["ISO 4138 circle<br/>ISO 7401 step / sweep"]
        O2["Nominal set:<br/>m, Iz, lf, lr, Cf0, Cr0,<br/>i_s, EPS params"]
        O1 --> O2
    end

    subgraph S[Sensors]
        A["δ, T_sens, ax, ay, r<br/>wheel speeds → v<br/>camera c0, c1"]
    end

    subgraph E[Online estimator - every 10 ms]
        B0["0. Bias removal<br/>(standstill / straight)"]
        B1["1. Predict<br/>bicycle + roll + EPS column<br/>with current params"]
        B2["2. Correct: EKF / UKF<br/>β, vy, φ_b, θ_g,<br/>b_r, b_ax, b_ay, T_driver"]
        B3{"3. Excitation gate:<br/>informative data?"}
        B4["4. Adapt Cf/m, Cr/m<br/>(RLS with forgetting)"]
        B5[5. Freeze params]
        B6["Observer weighting<br/>model-based vs kinematic"]
        B0 --> B1 --> B2 --> B3
        B3 -- yes --> B4
        B3 -- no --> B5
        B3 -.-> B6
        B4 -.-> B1
        B5 -.-> B1
    end

    subgraph U[Users of the result]
        C1["L2 lateral controller<br/>(LKA / LCA)"]
        C2["Hands-on / override logic"]
        C3["Closed-loop simulation<br/>and controller tuning"]
    end

    O2 --> B1
    A --> B0
    A --> B2
    B2 --> C1 & C2
    B4 --> C1
    B6 --> B2
```

---

# Example input and output data for parts (a)–(e)

Data is a CSV file:

- each row is a record at one point in time
- each column is a signal

## (a) Nominal parameters (offline)

**Input:** log of the vehicle driving in a circle on the test track, recorded 100 times per second.

| t (s) | δ steering angle (°) | a_y (m/s²) | r yaw rate (°/s) | v (m/s) |
| --- | --- | --- | --- | --- |
| 0.00 | 28.0 | 2.0 | 9.1 | 14.0 |
| 0.01 | 28.1 | 2.0 | 9.2 | 14.0 |
| 0.02 | 28.1 | 2.1 | 9.2 | 14.0 |

From lateral data alone, `m` and `C_f`, `C_r` cannot be separated (only ratios such as `C_f / m` are observable), so `m`, `l_f`, `l_r` must come from measurement. Steering ratio `i_s` needs no special sensor: it comes from the steering supplier's data or from turn plates / the wheel-alignment rig at end of line, and a static value is enough for L2 lane keeping, where steering angles are small.

**Input (measured, uploaded):** a list of parameters.

| Symbol | Value |
| --- | --- |
| `m` | 1650 kg |
| `l_f / l_r` | 1.2 m / 1.5 m |
| `i_s` | 15.5 |

**Output (estimated):** a list of parameters. `I_z` moves to the input table when it is measured.

| Symbol | Value |
| --- | --- |
| `I_z` | 2700 kg·m² |
| `C_{f0} / C_{r0}` | 80 000 / 95 000 N/rad |
| `K_us` | 2.1 °/g |

## (b) State parameter estimation (online)

**Input:** a new row every 10 ms

| t (s) | δ (°) | a_x | a_y | r (°/s) | v (m/s) | c0 | c1 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 12.00 | 0.1 | 0.0 | 0.50 | 0.3 | 25.0 | 0.01 | 0.0 |

**Output:** the unmeasured values.

| t (s) | β sideslip (°) | v_y (m/s) | φ_b bank (°) | θ_g grade (°) | b_r yaw rate bias (°/s) | b_ay a_y bias (m/s²) |
| --- | --- | --- | --- | --- | --- | --- |
| 12.00 | 0.1 | 0.04 | 2.9 | 0.0 | 0.3 | 0.0 |

## (c) Slow parameter adaptation (online)

Online, with only the production sensors, `m` cannot be separated from `C_f`, `C_r`: lateral signals only show ratios. Part (a) has scales, but part (c) has none while driving, so (c) estimates `Cf/m` and `Cr/m` (N/rad/kg), and `K_us = (1/L) · (lr / (Cf/m) − lf / (Cr/m))` needs only those ratios. `Iz/m`, `lf`, `lr` are held at nominal.

**Signals from sensors:**

| t (s) | δ (°) | a_x | a_y | r (°/s) | v (m/s) | c0 (1/m) | c1 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | 0.1 | 0.0 | 0.50 | 0.3 | 25.0 | 0.0000 | 0.0 |
| 20 | 20.0 | 0.0 | 3.30 | 6.4 | 25.0 | 0.0045 | 0.0 |
| 25 | 22.0 | 0.0 | 3.30 | 6.4 | 25.0 | 0.0045 | 0.0 |
| 40 | 0.2 | 0.0 | 0.10 | 0.3 | 33.0 | 0.0000 | 0.0 |

**States from (b):**

| t (s) | β (°) | v_y (m/s) | φ_b (°) | θ_g (°) | b_r (°/s) | b_ay (m/s²) |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | 0.1 | 0.04 | 2.9 | 0.0 | 0.3 | 0.0 |
| 20 | −0.4 | −0.17 | 2.9 | 0.0 | 0.3 | 0.0 |
| 25 | −0.4 | −0.17 | 2.9 | 0.0 | 0.3 | 0.0 |
| 40 | 0.0 | 0.00 | 0.0 | 0.0 | 0.3 | 0.0 |

**Combining the two tables above into the input of (c):**

| t (s) | Cf/m in | Cr/m in | a_y_corr | r_corr (°/s) | Gate (a_y_corr > 1 and v > 8) |
| --- | --- | --- | --- | --- | --- |
| 0 | 48.5 | 57.6 | 0.50 − 0.50 − 0 = **0.0** | 0.0 | NO |
| 20 | 48.5 | 57.6 | 3.30 − 0.50 − 0 = **2.8** | 6.1 | YES |
| 25 | 48.5 | 57.6 | **2.8** | 6.1 | YES |
| 40 | 43.6 | 57.6 | **0.1** | 0.0 | NO |

**Output:**

| t (s) | Gate flag | Cf/m (N/rad/kg) | Cr/m (N/rad/kg) | K_us (°/g) | σ(Cf/m) (N/rad/kg) | Action taken |
| --- | --- | --- | --- | --- | --- | --- |
| 0 | NO | 48.5 | 57.6 | 2.1 | 4.8 | Driving straight, keep values |
| 20 | YES | 48.5 | 57.6 | 2.1 | 4.8 | Gate just opened, RLS just started, no significant change yet |
| 25 | YES | 43.6 | 57.6 | 2.8 | 1.8 | RLS converged, `Cf/m` decreased, σ decreased |
| 40 | NO | 43.6 | 57.6 | 2.8 | 1.8 | On the highway, keep the new values |

## (d) EPS model (offline)

**Input:** sine sweep log, i.e. a torque command oscillating with increasing frequency.

| t (s) | Requested torque (Nm) | Steering angle δ (°) | Torque sensor (Nm) |
| --- | --- | --- | --- |
| 0.000 | 0.0 | 0.00 | 0.00 |
| 0.030 | 2.0 | 0.00 | 0.05 |
| 0.060 | 2.0 | 0.40 | 0.30 |

The 2.0 Nm command is present from 0.030 s, but the steering angle has not moved yet. That is the latency `τ_d`.

**Output:**

| EPS parameter | Value |
| --- | --- |
| Column inertia `J_c` | 0.04 kg·m² |
| Coulomb friction `T_fric` | 0.3 Nm |
| Torsion bar stiffness `k_tb` | 120 Nm/rad |
| Actuator latency `τ_d` | 30 ms |
| Bandwidth `f_bw` | 8 Hz |
| Rate limit `δ_rate` | 400 °/s |

A bandwidth `f_bw` of 8 Hz means the controller should not command oscillations faster than about 8 Hz.

## (e) Driver

### Simulation version (offline)

- **Input:** the road ahead, e.g. a point 20 m ahead, offset 0.5 m to the left.
- **Output:** virtual driver torque over time, together with the arm parameters.

| Arm parameter | Value |
| --- | --- |
| Stiffness `k_arm` | 3 Nm/rad |
| Damping `B_arm` | 0.2 Nm·s/rad |
| Reaction delay `τ_arm` | 150 ms |

### On-vehicle version (online)

| t (s) | Torque sensor (Nm) | EPS torque (Nm) | Aligning torque (Nm) | **Driver torque (Nm)** | **Hands-on** |
| --- | --- | --- | --- | --- | --- |
| 5.0 | 0.05 | 0.00 | 0.05 | 0.00 | NO |
| 8.0 | 1.00 | 0.30 | 0.10 | 0.60 | YES |
| 9.0 | 1.10 | 0.30 | 0.10 | 0.70 | YES |

Driver torque equals the sensor column minus the EPS column and the aligning column (1.00 − 0.30 − 0.10 = 0.60). From second 8, this value exceeds the threshold, so the vehicle reports hands-on.
