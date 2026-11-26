# Vehicle-Dynamics-Estimation

Estimates vehicle quantities that no production sensor measures, such as sideslip `β`, road bank and grade, sensor biases, cornering-stiffness ratios and driver torque, for an L2/L2+ lateral control feature.

Read PRD for more information ([PRD](docs/VDE-PRD-ENG.md)).

## Requirements

A web browser for the UI mock and presentation. The scripts in `script/` need Python 3.10+ and the packages in `requirements.txt` (`numpy`, `pyyaml`, `scipy`, `dash`, `plotly`; `matplotlib` only for benchmark plots).

## Installation

```bash
pip install -r requirements.txt
```

## How to run

Each tab / module (a)~(d) have their needed files listed in the sidebar.

If you don't have them yet, run the simulation module first [simulation_module-tutorial](script/sim/README.md)

| What | How |
| --- | --- |
| UI | `python -m script.app`, then open http://localhost:8050. |
| simulator | `python -m script.sim script/sim/configs/circle.yaml` |

simulated data files go to `data/sim/<scenario>/`

## Reproduce the full UI demo from a checkout (PowerShell)

Run from the repository root after installing the requirements.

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

Open http://localhost:8050 and use the following folders under `data/full-ui-demo`.

| Tab | Files to select |
| --- | --- |
| (a) Nominal | Use the ego and GT pair from each of `circle`, `step_steer`, and `sine_sweep`. Load `vehicle-measured.csv` from the circle case. |
| (d) EPS | Use the ego and GT pair from each of `step_steer`, `sine_sweep`, and `slow_ramp`. |
| (b) State, (c) Slow | Use the default B tích hợp at 100 Hz. For the slow update use `cf-drop-1676106`. For the straight-line control use `straight-1676505`. Upload the case's ego CSV, `vehicle-measured.csv`, `vehicle-nominal.csv`, and `road-tilt-observations.csv`. Run once and switch tabs. |
| (e) Driver | Use `lane_keep-ego.csv`, `lane_keep-sim-truth.csv`, `vehicle-measured.csv`, and `vehicle-handwheel.csv` from `lane_keep`. Set the nominal override to `script/sim/configs/lane_keep-nominal.csv`. For the closed-loop plots, open `lane_keep-closed-loop.csv` in the Closed loop section. |

The optional GT, simulator truth and reference files in the online sidebar
provide comparisons for the same run. The nominal CSV reproduces the demo's
starting parameters and overrides any result from (a).
