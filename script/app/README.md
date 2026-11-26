# UI, M11

Local Dash app: upload CSV files, run estimation, inspect plots and tables.

## Run

```bash
pip install -r requirements.txt
python -m script.app             # http://localhost:8050
```

## Online estimation

### Replay the two simulator demo cases

Generate the demo CSVs using the commands in the [repository README](../../README.md).
Each directory under `data/full-ui-demo` contains the CSVs from one simulator run.
Open **(c) Slow**, use the default B tích hợp at 100 Hz, then load the
ego CSV, `vehicle-measured.csv`, `vehicle-nominal.csv` and
`road-tilt-observations.csv` from the same folder. Click Run. Switch
between (b) and (c) to inspect state and slow-parameter estimates for that run.

The straight case should hold the nominal stiffness ratios throughout.
The front-stiffness drop case should apply one update at 22.39 s.
The worker runs the packaged estimator in `script/slow_runtime`
in a separate Python process. The scenario configs are in `script/sim/configs/online-demo`.

For an update that passes M5 and the existing confirmation, the worker also
fits yaw rate and lateral specific force on the two qualified measurement
windows. It uses the refined parameters only if they agree with the separate
window fits and pass the later measurement checks. The motion replay applies
them from the next sample. GT and simulator truth are read for scoring after
estimation.

Tab (b) and the `run_online` entry point default to **B tích hợp (Integrated B)** at 100 Hz. Upload raw simulator
ego, measured parameters (`m`, `lf`, `lr`, `steering_ratio`) and a nominal set
(`Cf0`, `Cr0`, `Iz`), or use the last nominal result from tab (a).
GT, simulator truth and reference parameters are optional scoring inputs.

| Mode | State and bias behavior |
|---|---|
| Integrated online B | Joint nominal bicycle posterior for vy/r/bank/b_ay, online gyro bias, stationary AX bias updates and qualified AX bias prediction during turns |
| Continuous B | The integrated bias channels with bounded lateral prediction across brief rejected wheel observations |
| Simulation estimates | Previous force-balance backend with finite startup calibration |
| Online bias comparison | Previous state backend and separate online bias estimates |
| Legacy baseline | Existing OnlinePipeline |

Integrated b_ay belongs to the same posterior as M3 state and is used in
`ay_corr = raw AY - gravity - b_ay`. b_ax produces corrected AX with ECU grade.
b_r produces corrected gyro for diagnostics; M3 yaw uses wheel/model information.
The corrected gyro is not fused as a second independent wheel-based aid.
Grade is ego Road slope converted by atan(percent/100) and causally filtered.

The simulation modes require declared M10 wheel/noise/projection and nominal
Cf/Cr/Iz assumptions, including 1.6 m wheel track. They keep M6 locked on the
state path. The gate settings apply to the legacy backend. The hands-on and
hysteresis settings also apply to M9 when steering calibration is supplied.
Missing evidence stays
unavailable. Original identity, timestamps, validity and expiry are retained.
50 Hz replay holds original even IMU sources; integrated/comparison hold AX/AY/
gyro while the previous simulation mode retains its original AX behavior.
GT/truth are read after runtime and aligned without interpolation.

Expand Sources / consumption for the current output contract. Native covariance
retains cross terms. Correction variances explicitly use upper bounds for unknown
raw/posterior correlation; bias bands are conditional ?2?. These do not authorize
M6 learning. Bank accuracy, model mismatch and coverage remain limited; hidden
roll/wheel asymmetry can yield false bias. This is a conditional simulation pilot.

## Driver M9 from simulator CSV

```bash
python -m script.sim script/sim/configs/lane_keep.yaml --out data/full-ui-demo
python -m script.app
```

Open **(e) Driver** with the default backend. From `data/full-ui-demo/lane_keep/`,
upload `lane_keep-ego.csv`, `vehicle-measured.csv`, and `vehicle-handwheel.csv`.
Use `script/sim/configs/lane_keep-nominal.csv` as the nominal override and
`lane_keep-sim-truth.csv` for scoring. Click Run online. To see the simulated
closed-loop motion, load `lane_keep-closed-loop.csv` under **Closed loop**.

M9 uses the original 100 Hz handwheel samples and the SI calibration exported
with the run. It smooths signed torque for hands-on detection, enters at
0.50 Nm after 0.15 s above threshold in one direction, and releases at 0.25 Nm.
Unavailable frames have a reason and the hands-on plot shows Unknown. The
table reports RMSE on paired samples, signal coverage and false hands-on rate.

## Units

Runtime values use SI. State plots show angles in degrees and yaw/gyro bias in
degrees/s. Acceleration uses m/s?; source, target and expiry times use seconds.

## Tests

```bash
python -m pytest tests/test_app.py tests/test_integrated_state_b.py tests/test_online_runtime_release.py
```

Portable integration tests generate temporary inputs with the tracked simulator.
Frozen-research parity tests in test_simulation_ui.py, test_bias_ui.py and
test_integrated_ui.py skip when optional local artifacts are absent. Research
datasets/reports are not runtime dependencies.

## Continuous B

Continuous B uses bounded prediction across brief rejected wheel observations.
Only a previously qualified state can coast, for at
most 60 ms; source counts and original measurement information do not advance.
Coasting points are predictions and are not native-qualified. Large/sustained
faults and invalid evidence remain unavailable.

An original-observer diagnostic can latch a nominal-model contradiction until
a new epoch/session. It shares the input signals and is not independent
measurement evidence. No correction is fused back as a second measurement.
M6 remains locked on the state path.

This preview improves continuity in some noisy-wheel cases; it does not
uniformly improve bank/bias transient accuracy or solve parameter mismatch.
Portable checks: `python -m pytest tests/test_state_continuity.py tests/test_state_continuity_ui.py`.
