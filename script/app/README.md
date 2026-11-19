# UI, M11

Local Dash app: upload CSV files, run estimation, inspect plots and tables.

## Run

```bash
pip install -r requirements.txt
python -m script.app             # http://localhost:8050
```

## Online estimation

Tab (b) defaults to **Integrated online B ? M6 locked**. Upload raw simulator
ego, measured parameters (`m`, `lf`, `lr`, `steering_ratio`) and a nominal set
(`Cf0`, `Cr0`, `Iz`), or use the last nominal result from tab (a).
GT, simulator truth and reference parameters are optional scoring inputs.

| Mode | State and bias behavior |
|---|---|
| Integrated online B | Joint nominal bicycle posterior for vy/r/bank/b_ay; online gyro/AX bias channels |
| Simulation estimates | Previous force-balance backend with finite startup calibration |
| Online bias comparison | Previous state backend and separate online bias estimates |
| Legacy baseline | Existing OnlinePipeline; programmatic run_online still defaults to this mode |

Integrated b_ay belongs to the same posterior as M3 state and is used in
`ay_corr = raw AY - gravity - b_ay`. b_ax produces corrected AX with ECU grade.
b_r produces corrected gyro for diagnostics; M3 yaw uses wheel/model information.
The corrected gyro is not fused as a second independent wheel-based aid.
Grade is ego Road slope converted by atan(percent/100) and causally filtered.

The simulation modes require declared M10 wheel/noise/projection and nominal
Cf/Cr/Iz assumptions, including 1.6 m wheel track. They keep M6 locked with zero
updates and nominal version0. Gate/hands-on controls are disabled in these modes.
Torque/hands-on stay unknown without their contract. Missing evidence stays
unavailable. Original identity, timestamps, validity and expiry are retained.
50 Hz replay holds original even IMU sources; integrated/comparison hold AX/AY/
gyro while the previous simulation mode retains its original AX behavior.
GT/truth are read after runtime and aligned without interpolation.

Expand Sources / consumption for the current output contract. Native covariance
retains cross terms. Correction variances explicitly use upper bounds for unknown
raw/posterior correlation; bias bands are conditional ?2?. These do not authorize
M6 learning. Bank accuracy, model mismatch and coverage remain limited; hidden
roll/wheel asymmetry can yield false bias. This is a conditional simulation pilot.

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
