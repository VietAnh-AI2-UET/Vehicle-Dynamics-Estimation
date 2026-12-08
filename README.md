# Vehicle-Dynamics-Estimation

A lane-keeping controller needs to know things about the car that no sensor measures: how much the car slides sideways, how tilted the road is, how far off each sensor is, how grippy the tyres are, and whether the driver is holding the wheel.

This project estimates those quantities from the sensors the car already has.

- What we build and why: [PRD](docs/VDE-PRD-ENG.md)
- How the pieces fit: [ARCHITECTURE.md](ARCHITECTURE.md)

## How it works

```mermaid
flowchart LR
    SIM["Simulator<br/>(fake test drives)"] --> CSV["CSV logs"]
    CAR["Test vehicle"] --> CSV
    CSV --> LOAD["Log Loader<br/>clean + align"]
    LOAD --> EST["Estimators<br/>(a)–(e)"]
    EST --> UI["Web UI<br/>plots + pass/fail"]
```

1. **Get data.** No real logs yet, so a simulator writes logs in the test-vehicle format.
2. **Clean it.** The Log Loader renames signals, converts units, and puts everything on one 100 Hz clock.
3. **Estimate.** Five features:
   - **(a) Nominal:** the car's base tyre grip and steering behaviour, learned online.
   - **(b) State:** sideways slide, road tilt, and sensor errors, every 10 ms.
   - **(c) Slow:** tyre grip as it changes while driving.
   - **(d) EPS:** how the power-steering column responds, learned online.
   - **(e) Driver:** driver torque and hands-on detection.
4. **Check.** The UI compares each estimate with the reference and shows pass/fail.

## Run

Needs Docker only.

```bash
sudo docker build -t vde .
sudo docker run --rm -p 8050:8050 -v "$PWD/data:/app/data" vde
```

The app runs at http://localhost:8050.

## User manual

### 1. Generate dataset

Click **Run simulator** to simulate all scenarios (7 single scenarios and 2 joined long drives) and generate sensor logs.

![Run simulator button](docs/images/ui-run-simulator.png)

Logs are written to `data/sim/` on your machine. See the [simulator guide](script/sim/README.md) for details.

### 2. Choose a test drive

In tabs **(a)** and **(d)**, open the **Test drive** dropdown in the sidebar:

![Test drive dropdown](docs/images/ui-select-test-drive.png)

- **Normal drive (6 segments, ~290 s):** 6 separate ISO test segment logs for tab **(a)** (`straight`, `lane_keep`, `circle`, `driver_override`, `lane_keep`, `circle`). For module (a) & (d) offline estimation.
- **Long drive (35 segments, 1200 s):** one joined 1200 s drive (`data/sim/long_drive/`) for tabs **(a)** and **(d)**, showing online parameters settling over time, simulating real user driving section. For module (a) & (d) offline estimation (comma ai method).
- **Long drive, grip ×0.85 from 800 s:** same 1200 s drive (`data/sim/long_drive_kstep/`) with tyre grip stepping down to 0.85× at 800 s, to test how online **(a)** and **(d)** track a grip change.

### 3. Run estimation

Each tab has a sidebar listing the input files needed for that estimator:

1. Upload the matching files from `data/sim/<scenario>/`, or click **Load test files** at the bottom of the sidebar to auto-fill every slot.
2. Click **Run online** at the bottom of the sidebar to start parameter estimation.

### Which files go where

Upload from `data/sim/`. **Load test files** fills every box automatically for the selected test drive (tabs **(a)** and **(d)**) or `driver_override` (tabs **(b)**, **(c)**, and **(e)**).

| Tab | Files |
| --- | --- |
| **(a) Nominal** | **Normal drive:** ego logs from `straight`, `lane_keep`, `circle`, `driver_override`, `lane_keep`, `circle`. **Long drive:** `long_drive-ego.csv` (or `long_drive_kstep-ego.csv`). Plus `vehicle-measured.csv`, `vehicle-nominal.csv`, and `vehicle-reference.csv` from `circle`. |
| **(d) EPS** | **Long drive:** `long_drive-ego.csv` (or `long_drive_kstep-ego.csv`). Optional ISO priors: ego logs from `step_steer`, `sine_sweep`, `slow_ramp`. Optional references: `long_drive-gt.csv` and `long_drive-sim-truth.csv` (or `long_drive_kstep-*`). |
| **(b) State, (c) Slow** | Default backend, 100 Hz. From `straight`, upload `straight-ego.csv`, `vehicle-measured.csv`, `vehicle-nominal.csv`, and `road-tilt-observations.csv`. Run once, then switch tabs. |
| **(e) Driver** | From `lane_keep`: `lane_keep-ego.csv`, `lane_keep-sim-truth.csv`, `vehicle-measured.csv`, `vehicle-handwheel.csv`. Nominal override: `script/sim/configs/lane_keep-nominal.csv`. Closed-loop plots: `lane_keep-closed-loop.csv`. |

The `gt`, `sim-truth`, and `reference` files are optional; they only add reference plots and scoring.
