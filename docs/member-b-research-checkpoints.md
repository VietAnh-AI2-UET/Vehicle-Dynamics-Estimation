# Member B: M2/M3 research checkpoints

Research code for sensor-bias removal (M2) and the state estimator (M3). It is for review, not production. It does not complete the M2/M3 PRD requirements.

## What exists

| Checkpoint | What it does | Limit |
| --- | --- | --- |
| C1: M2 | Finds the yaw-rate sensor's offset while the car stands still | Yaw only; acceleration offsets not solved |
| C2: M3 | Estimates sideways speed, yaw rate and yaw offset; reports slide angle and a health flag | Flat road, simple vehicle model |
| C3: replay | Runs M3 on the early simulator handoff and scores it | A test adapter, not the real M12 loader |
| C4: noise test | Tries the sensor noise declared in the handoff | Validation only; default unchanged |

Each checkpoint builds on the one before.

## Rules

- Code: runtime in `vde/`, readers and scorers in `benchmarks/`.
- The estimator reads only car sensors and declared vehicle values. Reference files are read later, for scoring only.
- Check the validity flag before using a number.
- Bias feedback is the **total** offset from the raw sensor. Don't subtract it twice.
- Units are SI. Axes: x forward, y left, yaw positive counter-clockwise.

## Run

```powershell
python -m pip install -r requirements.txt -r requirements-dev.txt
python -m pytest -q -rs
```

Tests that need the external simulator handoff skip without it. A skip is not a pass: report passed, skipped and failed counts separately.

Benchmarks (write output outside the repo):

```powershell
$out = Join-Path $env:TEMP 'vde-member-b'
python -m benchmarks.m2_robustness  --output "$out/m2"
python -m benchmarks.m3_validation  --output "$out/m3-smoke.json"
python -m benchmarks.m3_end_to_end  --output "$out/m3-replay.json"
python -m benchmarks.m3_robustness  --output "$out/m3-robustness.json"
```

## Optional simulator handoff

Get the `m10-v0.1` straight/circle handoff from Member A and place it at `data/vde_m10_v0_straight_circle/vde_sim/`. It is git-ignored; never commit it. Then:

```powershell
python -m benchmarks.m10_v0_replay --handoff data/vde_m10_v0_straight_circle/vde_sim --output "$out/m10.json"
python -m benchmarks.m10_noise_availability --handoff data/vde_m10_v0_straight_circle/vde_sim --output "$out/m10-noise.json"
```

## Known limits

- **Bias can be fooled:** a wrong vehicle model or steering offset can look like a valid sensor offset.
- **Drift:** offsets that change while driving are not reliably tracked.
- **Recovery:** a bad start can trap the estimator; only a manual reset fixes it.
- **Missing states:** bank, grade, roll and acceleration offsets are not estimated here.
- **Real-time:** desktop timing says nothing about the ECU.
