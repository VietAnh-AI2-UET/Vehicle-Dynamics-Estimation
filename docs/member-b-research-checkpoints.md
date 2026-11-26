# Member B M2/M3 research checkpoints

This checkpoint provides a yaw-bias initialization baseline, a conditional planar state estimator, and offline research validation. It is intended for code and scientific review. It does not establish production readiness or complete the M2/M3 PRD requirements.

## Implemented scope

| Checkpoint | Implementation | Review boundary |
| --- | --- | --- |
| C1: M2 | Standstill qualification, robust one-time yaw-bias initialization, total-bias feedback and seed/lifecycle interfaces | Yaw only; acceleration-bias calibration remains unresolved |
| C2: M3 | Three-state EKF with state `(vy, r, b_r)`, derived sideslip beta, health/validity reporting, normalized replay and synthetic controls | Conditional planar bicycle model with explicit nominal vehicle and sensor assumptions |
| C3: offline M10 v0 replay | Dataset-specific CSV conversion, declared source timing, nominal-parameter loading and separate scoring | Validation adapter, not the production M12 loader |
| C4: declared noise experiment | Explicit metadata-derived gyro variance and availability/integrity controls | VALIDATION ONLY; original baseline remains unchanged |

C2 depends on C1. C3 depends on C2, and C4 depends on C3 and the synthetic controls. M3 tests reuse feedback fixtures, while M3 benchmarks reuse M2's explicit synthetic configuration. Keep those dependencies when reviewing or selecting commits.

M2 requires trustworthy standstill/motion evidence; it cannot prove physical zero rotation from a convenient speed value alone. M3 estimates lateral velocity, yaw rate and total gyro bias relative to the raw sensor. Beta is derived from lateral and longitudinal velocity. Bank, grade, roll and acceleration biases are not additional estimated states in this implementation.

## Interfaces and conventions

Runtime modules live in `vde/`; offline readers, generators and scorers live in `benchmarks/`.

- `Signal(value, valid, source_t)` carries an observation, its upstream health flag and its original observation timestamp. A held sample preserves its value and `source_t`; a new grid row is not necessarily a new measurement.
- `GateSample` supplies grid time, standstill, longitudinal speed, raw yaw rate and optional wheel signals ordered FL/FR/RL/RR. The wheel evidence required by a run is explicitly configured.
- `M2InputFrame` identifies the session, sensor epoch and cycle and carries raw measurements. `BiasFeedbackIntegrator` issues correction frames, seed offers and M3 update permissions under explicit policies.
- `EKFInput` combines the M2-issued bias input with synchronized longitudinal speed and handwheel angle. The caller declares nominal mass, inertia, geometry, stiffnesses and steering ratio, numeric EKF settings and model assumptions.
- `EKFResult` includes state/covariance, optional `vy_mps`, yaw rate, sideslip, total yaw bias, health, validity, update/innovation diagnostics and feedback. Check validity and health before using an estimate; a number alone is not permission to apply it.
- Feedback is TOTAL bias relative to raw ego, not an incremental residual to subtract twice. Process cycle k before staging its feedback for a later cycle. Seed evidence must not be reused as independent measurement information.

Internal quantities are SI: seconds, m/s, m/s2, radians and rad/s. Coordinates are at CoG, x forward, y left and positive yaw counterclockwise. Speed means body-longitudinal velocity at CoG, not GPS speed magnitude. Input steering is handwheel angle; the model divides by steering ratio exactly once.

`benchmarks/m3_pipeline.py` reads an already normalized `VDE_NORMALIZED_EGO_V1` schema. It requires identity columns `session_id`, `sensor_epoch`, `m3_epoch`, `cycle_id`, `t`; each channel has value, `_valid` and `_source_t` columns. Channels are `standstill`, `v`, `r`, `ax`, `ay`, `delta_sw`, `v_fl`, `v_fr`, `v_rl`, `v_rr`. The manifest declares coordinates, units, the 0.01 s processing period and production-ego provenance or explicit unavailability. CSV booleans are `true`/`false`. Exact schemas are exported as `EGO_COLUMNS`, `REFERENCE_COLUMNS` and `SIGNAL_UNITS` in that module.

The normalized reader does not convert units, interpolate, infer source timing or substitute missing sensors. Those are upstream responsibilities. The v0 replay adapter performs conversions only for its specific documented handoff contract, including km/h to m/s and degrees to radians, and preserves declared held-sample timing.

## Dependencies and setup

Verified development environment: CPython 3.10.11, NumPy 1.26.4 and pytest 9.0.3. Other environments have not been qualified by this checkpoint. M2 runtime uses the Python standard library; M3 requires NumPy. Development requirements do not automatically include runtime requirements.

From the repository root, in a Python environment of your choice:

```powershell
python -m pip install -r requirements.txt -r requirements-dev.txt
python -m pytest -q -p no:cacheprovider -rs
git diff --check
```

The installed-data review baseline was 390 passing tests. A clone without the external handoff intentionally skips data-dependent tests. Report passed, skipped and failed counts separately; a skipped integration test is not an integration pass.

## Reproduction

Synthetic M2/M3 tests run without M10 files. Benchmarks emit new captures and do not constitute an ECU timing qualification. The following PowerShell commands keep generated output outside the checkout; choose fresh output names for each run:

```powershell
$validationDir = Join-Path $env:TEMP 'vde-member-b-research-validation'
New-Item -ItemType Directory -Force -Path $validationDir | Out-Null
python -m benchmarks.m2_robustness --output (Join-Path $validationDir 'm2-run-1')
python -m benchmarks.m3_validation --output (Join-Path $validationDir 'm3-smoke-1.json')
python -m benchmarks.m3_end_to_end --output (Join-Path $validationDir 'm3-replay-1.json')
python -m benchmarks.m3_robustness --output (Join-Path $validationDir 'm3-robustness-1.json')
```

Run each module with `--help` for trial counts, seeds, sample lengths and normalized-replay options. Synthetic captures record settings and seed choices. Host timing varies even when seeded numerical results are repeatable. The end-to-end harness may audit an adjacent external visualizer example directory if present; that audit is distinct from synthetic results and does not make that directory a runtime dependency.

## Optional external M10 v0 handoff

Obtain the documented `m10-v0.1` straight/circle handoff separately from Member A. Do not manufacture missing ego, GT or metadata files. For dataset-dependent tests, install it at:

```text
data/vde_m10_v0_straight_circle/vde_sim/
  README_DATA.md
  load_min.py
  out/
    straight_s42/
    circle_lin_s42/
    circle_s42/
```

Each run directory requires `ego.csv`, `gt.csv`, `truth.csv`, `nominal_params.csv` and `meta.json`. Retain the supplied signal conventions, update-row timing and checksums. The adapter checks the declared grid, units, coordinate/speed/steering semantics and file contract. Nominal vehicle values come from `nominal_params.csv`, not simulator fault/config echoes. An explicit settings override cannot replace that nominal vehicle source.

The handoff is not included in this checkpoint. Existing `/data/*` ignore rules exclude it. Do not commit exports, archives or generated validation results. For reproduction, record the handoff version and hashes printed in the new replay capture and compare them with the sender's contract; matching a filename is insufficient.

After installing the handoff, use an existing fresh output directory as above:

```powershell
python -m benchmarks.m10_v0_replay --handoff data/vde_m10_v0_straight_circle/vde_sim --output (Join-Path $validationDir 'm10-baseline-1.json')
python -m benchmarks.m10_noise_availability --handoff data/vde_m10_v0_straight_circle/vde_sim --negative-trials 12 --negative-samples 600 --output (Join-Path $validationDir 'm10-declared-noise-1.json')
```

The CLI accepts another handoff location with `--handoff`; the dataset-dependent tests use the default path above. Without the handoff, tests in `test_m10_v0_replay.py` and `test_m10_noise_availability.py` explicitly skip dependent cases. They do not silently substitute synthetic data.

One historical regression test, `test_baseline_replay_matches_saved_milestone4`, additionally uses a local ignored historical capture. It skips when that capture is unavailable. That private capture is not distributed or required to run the independent synthetic tests; its absence must be disclosed when comparing test totals. Do not copy internal reports into the repository to avoid the skip.

## Original R and declared-noise experiment

All runtime numeric settings are explicit experiment choices, not trusted production calibrations. `experiment_settings()` preserves the original gyro measurement variance `R = 1e-8 (rad/s)^2`. Default v0 replay preserves that baseline and uses `wait_for_seed` unless another start mode is explicitly selected.

`M10_V0_DECLARED_GYRO_R_VALIDATION_ONLY` reads gyro `noise_sigma` and `quantum` from the handoff signal metadata. For the declared SD 0.1 deg/s and quantization step 0.01 deg/s:

```text
R_validation = (0.1*pi/180)^2 + (0.01*pi/180)^2/12
             = 3.0487126763653087e-6 (rad/s)^2
```

The quantization term is a uniform-independent error approximation. The profile changes only R; it does not change Q, initial P/means, operating envelopes, NIS thresholds, M2 gates, feedback policies, start mode or nominal vehicle values. `apply_profile(..., declared=False)` leaves settings unchanged. The declared alternative is an explicit offline selection, not a replacement default, adaptive noise estimator or truth-fitted calibration.

Better availability under a matching sensor declaration does not establish correct bias under model/steering mismatch or drift. Retain negative controls and their false-valid counts when reviewing this profile.

## Runtime/reference separation

Estimator runtime consumes ego signals, declared nominal parameters and the selected sensor/processing contract. It does not consume GT/truth files, injected fault answers or reference-derived support masks. Reference files are read separately for scoring after runtime results are produced. Changing reference annotations must not alter runtime health, validity, feedback or reset decisions.

Offline RMSE excludes invalid estimates rather than scoring them as zeros. Availability, invalidity, non-convergence and false-valid denominators accompany valid-only errors. A passing test that asserts a false-valid failure remains visible is a regression guard for a known limitation, not evidence that the failure is fixed.

## Remaining limitations

- **Bias integrity:** stiffness, nominal-model and steering gain/zero errors can be absorbed into a seemingly valid yaw-bias estimate. Small innovations and covariance do not independently certify physical bias accuracy. Negative controls deliberately expose this ambiguity.
- **Drift:** one-time calibration and the current bias process model do not guarantee reliable in-motion drift tracking or separation from model errors.
- **Autonomous recovery:** ordinary supported-domain return is exercised, but startup outliers can trap an outside-envelope posterior. A predetermined coordinator epoch reset can restore a test case; it is not an autonomous detector or a qualified uncertainty/reinitialization policy.
- **Unimplemented states:** road bank, grade, roll and acceleration-bias estimation remain unsupported. Unresolved acceleration bias is not a valid zero estimate. This is not complete all-axis FR-B3/AC-04 or bicycle-plus-roll PRD coverage.
- **Production M12:** the normalized replay reader is not a production loader; the v0 adapter's finite-file availability and declared zero-latency update rules do not establish arbitrary vehicle sensor health, latency, interpolation or provenance.
- **Real-time operation:** desktop latency distributions and bounded retained runtime structures do not prove target-ECU WCET, allocation limits, scheduling or deadline compliance. The offline scorer stores trajectories and has a different memory purpose.

Current model assumptions must be independently justified by the caller. Stronger integrity, recovery, production-integration or PRD-completion claims require separately reviewed work. This checkpoint changes no Member A simulator or M12 implementation and makes no production-readiness claim.
