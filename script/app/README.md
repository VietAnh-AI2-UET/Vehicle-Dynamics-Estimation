# UI (M11)

A local web app: upload CSV files, press Run, see estimates vs references.

## Run

```bash
pip install -r requirements.txt
python -m script.app             # http://localhost:8050
```

Make the demo files first with the commands in the [repository README](../../README.md).

## Tabs

| Tab | Sidebar | What you upload | What you see |
| --- | --- | --- | --- |
| (a) Nominal | A | Circle, step, sweep logs + measured parameters | Base tyre grip, understeer, predicted vs `gt` |
| (d) EPS | D | Step, sweep, slow-ramp logs | Column values, delay, limits |
| (b) State | O | Online ego log + vehicle files | Slide, road tilt, sensor offsets over time |
| (c) Slow | O | same run as (b) | Tyre grip per kg over time, when updates happened |
| (e) Driver | O | same run, plus handwheel calibration | Driver torque, hands-on flag; closed-loop plots |

Run (a) first: its result becomes the start values for (b), (c), (e). Or upload a nominal file instead.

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

**(b)/(c) slow update:** open (c), keep the default backend at 100 Hz. From `data/full-ui-demo/cf-drop-1676106/` upload the ego CSV, `vehicle-measured.csv`, `vehicle-nominal.csv`, `road-tilt-observations.csv`. Run. Expect one tyre-grip update at 22.39 s. The `straight-1676505` case is the control: grip should stay at nominal.

**(e) driver:** from `data/full-ui-demo/lane_keep/` upload `lane_keep-ego.csv`, `vehicle-measured.csv`, `vehicle-handwheel.csv`; nominal override `script/sim/configs/lane_keep-nominal.csv`; truth `lane_keep-sim-truth.csv`. Run online. For closed-loop plots, load `lane_keep-closed-loop.csv` under **Closed loop**.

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
