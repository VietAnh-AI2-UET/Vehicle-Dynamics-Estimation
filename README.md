# Vehicle-Dynamics-Estimation

Estimates vehicle quantities that no production sensor measures, such as sideslip `β`, road bank and grade, sensor biases, cornering-stiffness ratios and driver torque, for an L2/L2+ lateral control feature. The planned product is a simulator script plus a UI that loads its CSV files ([PRD](docs/VDE-PRD-ENG.md)).

## Requirements

A web browser for the UI mock and presentation. The scripts in `script/` need Python 3.10+ and the packages in `requirements.txt` (`numpy`, `pyyaml`, `scipy`).

## Installation

```bash
pip install -r requirements.txt
```

## How to run

There is no application to run yet. What you can open today:

| What | How |
| --- | --- |
| UI mock | Open `ui/index.html` in a browser. It is HTML and CSS only, with no backend or real data |
| Presentation | Open `presentation/slideshow.html` in a browser |

The simulator in `script/sim/` is an empty skeleton. Once implemented it will run with `python -m script.sim script/sim/configs/circle.yaml` and write its files to `data/sim/<scenario>/`.

## How to run tests

The repo has no tests yet.

## Documentation

| Document | Content |
| --- | --- |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Module map, planned flow, vocabulary |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Conventions and how to open a PR |
| [docs/VDE-PRD-ENG.md](docs/VDE-PRD-ENG.md) | Requirements, metrics, risks, open questions |
| [docs/signal-mapping.md](docs/signal-mapping.md) | Parameter meanings, signal names, units, resampling, reference tiers |
| [docs/roadmap.md](docs/roadmap.md) | 4-week plan and module ownership |
| [script/sim/FILE-FORMATS.md](script/sim/FILE-FORMATS.md) | Layout of every simulator input and output file |
| [script/sim/README.md](script/sim/README.md) | How to run the simulator and make a new scenario |
| [script/sim/ARCHITECTURE.md](script/sim/ARCHITECTURE.md) | Simulator layout and data flow |
| [script/sim/FUNCTIONS.md](script/sim/FUNCTIONS.md) | Every simulator class and function, by file |
| [script/estimators/nominal/README.md](script/estimators/nominal/README.md) | How to run nominal identification (a) |
| [script/estimators/nominal/ARCHITECTURE.md](script/estimators/nominal/ARCHITECTURE.md) | Nominal identification layout and data flow |
| [script/estimators/nominal/FUNCTIONS.md](script/estimators/nominal/FUNCTIONS.md) | Every nominal identification class and function, by file |
| [script/estimators/EPS/README.md](script/estimators/EPS/README.md) | How to run EPS identification (d) |
| [script/estimators/EPS/ARCHITECTURE.md](script/estimators/EPS/ARCHITECTURE.md) | EPS identification layout, data flow, model |
| [script/estimators/EPS/FUNCTIONS.md](script/estimators/EPS/FUNCTIONS.md) | Every EPS identification class and function, by file |
| [script/estimators/EPS/FILE-FORMATS.md](script/estimators/EPS/FILE-FORMATS.md) | EPS identification input and output files |
| [script/log_loader/README.md](script/log_loader/README.md) | How to run the log loader (M12) |
| [script/log_loader/ARCHITECTURE.md](script/log_loader/ARCHITECTURE.md) | Log loader layout and data flow |
| [script/log_loader/FUNCTIONS.md](script/log_loader/FUNCTIONS.md) | Every log loader function, by file |
| [script/log_loader/FILE-FORMATS.md](script/log_loader/FILE-FORMATS.md) | Raw input and cleaned output files |
