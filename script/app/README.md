# UI (M11)

A local web app: upload CSV files, press Run, see estimates vs references.

## Run

```bash
pip install -r requirements.txt
python -m script.app             # http://localhost:8050
```

Make the demo files first: press **Run simulator** at the top of the page (every scenario → `data/sim/`).

## Tabs

| Tab | Sidebar | What you upload | What you see |
| --- | --- | --- | --- |
| (a) Nominal | A | Drive segments (ego) + measured parameters + stiffness prior | `k`, `i_s`, steering offset learned online; `Cf`, `Cr`, `K_us`; yaw-rate check |
| (d) EPS | D | Drive segments (ego) + optional ISO logs (step, sweep, ramp) for the prior | `K_lat`, friction `u_fr` learned online; torque vs cornering cloud |
| (b) State | O | Online ego log + vehicle files | Slide, road tilt, sensor offsets over time |
| (c) Slow | O | same run as (b) | Tyre grip per kg over time, when updates happened |
| (e) Driver | O | same run, plus handwheel calibration | Driver torque, hands-on flag; closed-loop plots |

Tabs (a) and (d) run the online estimators of `script/estimators/online/` (openpilot `paramsd` / `torqued` style). The offline ISO identification (`script/estimators/nominal`, `EPS`) is no longer on the page; its code stays in the repo (the online modules reuse its vehicle model, and its `nominal-set.csv` is a good stiffness prior).

Run (a) first: the learned `Cf`, `Cr` (and `Iz`) become the start values for (b), (c), (e). Or upload a nominal file instead.

**Load test files** in (a) and (d) fills the normal drive from `data/sim` (straight, lane_keep, circle, driver_override, lane_keep, circle). In (a) the prior is the simulator's `vehicle-nominal.csv`; type Cf0, Cr0 by hand to try a wrong prior, and k_tbar = 115 to correct the torsion-bar twist. In (d), the simulator's ISO logs give a negative K_lat0 (no tyre aligning torque in open-loop EPS torque): set the band to 0.

## Online backends (Sidebar O)

| Backend (UI label) | What it is |
| --- | --- |
| Integrated B (`B tích hợp`, default) | One estimator for state and sensor offsets together |
| Continuous B (`B liên tục`) | Same, but bridges short sensor dropouts (max 60 ms) |
| Simulation estimates (`Ước lượng mô phỏng`) | Older backend |
| Bias comparison (`So sánh độ lệch cảm biến`) | Older backend + separate offset estimates |
| Legacy (`Bộ ước lượng cũ`) | Original pipeline |

IMU rate: 100 Hz (default) or 50 Hz.

## Demo walkthroughs

**(b)/(c) slow update:** open (c), keep the default backend at 100 Hz. From `data/sim/straight/` upload the ego CSV, `vehicle-measured.csv`, `vehicle-nominal.csv`, `road-tilt-observations.csv`. Run. Grip should stay at nominal (no update).

**(e) driver:** from `data/sim/lane_keep/` upload `lane_keep-ego.csv`, `vehicle-measured.csv`, `vehicle-handwheel.csv`; nominal override `script/sim/configs/lane_keep-nominal.csv`; truth `lane_keep-sim-truth.csv`. Run online. For closed-loop plots, load `lane_keep-closed-loop.csv` under **Closed loop**.

Hands-on turns on at 0.50 Nm held for 0.15 s, and off below 0.25 Nm.

## What to keep in mind

- `gt`, truth and reference files are optional. They are read only after estimation, for scoring.
- (c) runs the packaged slow-parameter code in `script/slow_runtime/` in a separate process.
- The tyre-grip learner stays locked inside the state backends; updates come only from the (c) path.
- These online estimators are simulation prototypes, not validated on real data.
- Plots show degrees; everything inside is SI.

## Test

```bash
python -m pytest tests/test_app.py tests/test_integrated_state_b.py tests/test_online_runtime_release.py
```

Some UI tests skip when optional local research data is missing.

## Member B demo and validation

Generate the three CSV bundles from the repository root, then start the UI:

```bash
python -m benchmarks.prepare_member_b_demos --out data/member-b-tab-demos
python -m script.app --member-b-demo data/member-b-tab-demos --port 8071
```

Open http://127.0.0.1:8071/. The State tab uses the 3-degree banked turn, Slow uses the front-stiffness drop, and Driver uses the hands-on/off lane-keeping run. Each tab loads its own ego, GT, truth, measured and nominal files. Slow also loads the independent tilt observations; Driver loads handwheel calibration.

Use `python -m script.app --override-demo --port 8069` for the two scheduled driver interventions. [Override results](../../docs/m9-override-handover.md) and [hands-on validation](../../docs/m9-hands-on-simulation-study.md) describe the scope and remaining limitations.

Reproduce the bank/dropout comparison with `python -m benchmarks.member_b_bank_dropout --out results/bank.csv`. M6 stays locked on the state-estimation path.
