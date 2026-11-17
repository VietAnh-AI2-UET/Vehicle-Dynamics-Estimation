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