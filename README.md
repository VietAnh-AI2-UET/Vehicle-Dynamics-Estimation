# Vehicle-Dynamics-Estimation

Estimates vehicle quantities that no production sensor measures, such as sideslip `β`, road bank and grade, sensor biases, cornering-stiffness ratios and driver torque, for an L2/L2+ lateral control feature. The planned product is a simulator script plus a UI that loads its CSV files ([PRD](docs/VDE-PRD-ENG.md)).

**Current state:** only the log loader (`vde/log_loader.py`) and its tests are implemented. The estimators, the simulator and the working UI are not written yet. `ui/` is a static mock.

## Requirements

- Python 3 with `venv`. TODO: confirm the minimum Python version. No version is pinned; the tests pass on Python 3.14.8.
- Packages from `requirements.txt`: `numpy`, `pandas`, `pytest`, with no version pins. The tests pass on numpy 2.5.4, pandas 3.1.1 and pytest 9.2.0.

## Installation

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

`.venv/` is not listed in `.gitignore`. Python 3.13+ writes its own ignore file inside the venv; on older versions, keep the venv outside the repo.

## How to run

There is no application entry point yet. What you can use today:

| What | How |
| --- | --- |
| Log loader | Import it from the repo root, as below. `vde` is not an installable package |
| UI mock | Open `ui/index.html` in a browser. It is HTML and CSS only, with no backend or real data |
| Kickoff deck | Open `presentation/deck.html` in a browser |

```python
from vde.log_loader import load_log

log = load_log("path/to/log.csv")  # optional: truth="path/to/truth.csv"
log.ego                            # estimator input, SI units on a 100 Hz grid
log.refs                           # scoring references derived from gt
log.missing_columns("a")           # required columns this log lacks for feature (a)
```

No real log exists yet, so the CSV layout is an assumption. See [ADR 0004](docs/adr/0004-assume-one-wide-csv-per-log.md).

## How to run tests

Run from the repo root:

```bash
python -m pytest tests/
```

Use `python -m pytest`, not bare `pytest`. Nothing puts the repo root on the import path, so bare `pytest` fails with `ModuleNotFoundError: No module named 'vde'`.

## Documentation

| Document | Content |
| --- | --- |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Module map, main flow, boundaries |
| [docs/adr/](docs/adr/) | Architecture decisions |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Conventions and how to open a PR |
| [docs/VDE-PRD-ENG.md](docs/VDE-PRD-ENG.md) | Requirements, metrics, risks, open questions |
| [docs/signal-mapping.md](docs/signal-mapping.md) | Signal names, units, resampling, reference tiers |
| [docs/problem-definition.md](docs/problem-definition.md) | Problem background and symbol definitions |
| [docs/roadmap.md](docs/roadmap.md) | 4-week plan and module ownership |
