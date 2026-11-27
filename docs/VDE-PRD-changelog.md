# PRD Changelog

Newest first. Current version: 0.7.

## 0.7 text rewrite (27 Nov 2026)
- PRD rewritten in plain words; formulas removed. IDs, targets, priorities and decisions unchanged.

## 0.6 → 0.7
- Each test has two files: an `ego` log and an optional `gt` log, joined on time by M12.
- Bias removal is step 0. New (e) section feeds driver torque and hands-on to the controller.
- `No reference` rows show the estimate with an empty reference.
- (d) outputs aligned across the PRD; new targets for `k_tb`, `B_c`, `J_c`.
- M2 sets starting biases; M3 tracks them. M9 (not M3) computes driver torque.
- The driver model (M8) is simulation only.

## 0.5 → 0.6
- Real signal list arrived (`motion-signal-list.csv`). Names, units, rates in `signal-mapping.md`.
- M12 preprocessing step added: rename, convert units, resample to 100 Hz.
- Camera `c0`, `c1` and `T_req` are optional (not in the list). Without `T_req`, (d) uses motor torque.
- `gt` gives signals only; reference parameters and driver-torque references come from the simulator.
- Three reference tiers: `Reference`, `Approximate reference`, `No reference`. Only `Reference` passes or fails.
- New predicted-vs-`gt` checks. ECU signals shown as baselines, never as references.
- New FR-U8–U12, FR-S7, AC-16–20, R18–R24.

## 0.4 → 0.5
- (c) adapts `Cf/m`, `Cr/m` and outputs `K_us`, instead of `m`, `Cf`, `Cr` (they can't be separated online).
- AC-06, AC-07 redefined on the ratios. New R16, R17.
- Symbols added for every parameter.

## 0.3 → 0.4
- Steering ratio becomes a required measured value. `Iz` is the only optional row.
- New AC-15 (missing measured row blocks the run), FR-A6 (steering-ratio check), R15.

## 0.2 → 0.3
- (a) no longer estimates `m`, `lf`, `lr`: they are measured inputs, never scored.
- `Cf0`, `Cr0`, `K_us` always estimated and scored. Fixed-priors option removed.

## 0.1 → 0.2
- The UI no longer simulates; all data enters as uploaded CSV files.
- The simulator becomes a separate script that writes the test-vehicle format.
- "Ground truth" renamed "Reference". One sidebar per workflow, each with its own Run.
