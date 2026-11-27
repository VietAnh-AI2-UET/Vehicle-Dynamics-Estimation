# Vehicle-Dynamics-Estimation

A lane-keeping controller needs to know things about the car that no sensor measures: how much the car slides sideways, how tilted the road is, how far off each sensor is, how grippy the tyres are, and whether the driver is holding the wheel.

This project estimates those things from the sensors the car already has.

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
2. **Clean it.** The Log Loader renames signals, converts units and puts everything on one 100 Hz clock.
3. **Estimate.** Five features:
   - **(a) Nominal:** the car's base tyre grip and steering behaviour, once per car model.
   - **(b) State:** sideways slide, road tilt and sensor errors, every 10 ms.
   - **(c) Slow:** tyre grip as it changes while driving.
   - **(d) EPS:** how the power-steering column responds.
   - **(e) Driver:** driver torque and hands-on detection.
4. **Check.** The UI compares each estimate with the reference and shows pass/fail.

## Install

Python 3.10+.

```bash
pip install -r requirements.txt
```

## Run

| What | Command |
| --- | --- |
| Simulator | `python -m script.sim script/sim/configs/circle.yaml` (writes to `data/sim/circle/`) |
| UI | `python -m script.app`, then open http://localhost:8050 |
| Tests | `python -m pytest` |

Each UI tab lists the files it needs in its sidebar. Make them with the simulator first ([simulator guide](script/sim/README.md)).

## Full UI demo

Generate every demo case (PowerShell, from the repo root):

```powershell
foreach ($case in 'circle', 'step_steer', 'sine_sweep', 'slow_ramp') {
    python -m script.sim "script/sim/configs/$case.yaml" --slow-inputs --out data/full-ui-demo
}
foreach ($case in 'cf-drop-1676106', 'straight-1676505') {
    python -m script.sim "script/sim/configs/online-demo/$case/$case.yaml" --slow-inputs --out data/full-ui-demo
}
python -m script.sim script/sim/configs/lane_keep.yaml --out data/full-ui-demo
python -m script.app
```

Then load these files from `data/full-ui-demo`:

| Tab | Files |
| --- | --- |
| (a) Nominal | ego + gt from `circle`, `step_steer`, `sine_sweep`. `vehicle-measured.csv` from `circle`. |
| (d) EPS | ego + gt from `step_steer`, `sine_sweep`, `slow_ramp`. |
| (b) State, (c) Slow | Default backend, 100 Hz. Use `cf-drop-1676106` (tyre grip drop) or `straight-1676505` (control case). Upload its ego CSV, `vehicle-measured.csv`, `vehicle-nominal.csv`, `road-tilt-observations.csv`. Run once, then switch tabs. |
| (e) Driver | From `lane_keep`: `lane_keep-ego.csv`, `lane_keep-sim-truth.csv`, `vehicle-measured.csv`, `vehicle-handwheel.csv`. Nominal override: `script/sim/configs/lane_keep-nominal.csv`. Closed-loop plots: `lane_keep-closed-loop.csv`. |

The gt, truth and reference files are optional. They only add comparisons.
