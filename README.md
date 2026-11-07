# Vehicle-Dynamics-Estimation

Estimates vehicle quantities that no production sensor measures, such as sideslip `β`, road bank and grade, sensor biases, cornering-stiffness ratios and driver torque, for an L2/L2+ lateral control feature. The planned product is a simulator script plus a UI that loads its CSV files ([PRD](docs/VDE-PRD-ENG.md)).

**Current state:** the repo holds documents, a static UI mock and a kickoff deck. No application code exists yet.

## Requirements

A web browser. `requirements.txt` is empty because nothing needs installing yet.

## Installation

None.

## How to run

There is no application to run yet. What you can open today:

| What | How |
| --- | --- |
| UI mock | Open `ui/index.html` in a browser. It is HTML and CSS only, with no backend or real data |
| Kickoff deck | Open `presentation/deck.html` in a browser |

## How to run tests

The repo has no tests yet.

## Documentation

| Document | Content |
| --- | --- |
| [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) | Module map, planned flow, boundaries |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Conventions and how to open a PR |
| [docs/VDE-PRD-ENG.md](docs/VDE-PRD-ENG.md) | Requirements, metrics, risks, open questions |
| [docs/signal-mapping.md](docs/signal-mapping.md) | Signal names, units, resampling, reference tiers |
| [docs/problem-definition.md](docs/problem-definition.md) | Problem background and symbol definitions |
| [docs/roadmap.md](docs/roadmap.md) | 4-week plan and module ownership |
