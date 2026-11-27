# PRD Changelog

Changes to `VDE-PRD-ENG.md`, newest first. Current version: 0.7.

## Changes from 0.6
- Inputs arrive as two files per test: an `ego` log and an optional `gt` log, joined on `t` by M12 (1.3, 4.4, use cases, sidebars, FR-S7, FR-U8, AC-14, AC-16). M12 no longer splits `ego` from `gt`.
- Overall flow (4.1): two CSV files and two loaders; bias removal is step 0 with no feature letter; new (e) section (`T_driver`, hands-on) feeding the controller; Scoring receives estimates and `gt`-derived references.
- `No reference` rows show the estimate with the reference left empty (Section 3, FR-U3).
- (d) outputs aligned: `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate` in UC-04, FR-D1 and tab (d). New metric rows: `k_tb` ≤ 5%, `B_c` ≤ 10%, `J_c` ≤ 15% (No reference).
- M2 sets initial biases; M3 tracks `b_r`, `b_ax`, `b_ay` as states. `T_driver` moved out of M3 (M9 computes it).
- The (e) driver model (M8) is simulation only: its parameters come from the M10 config, not from logs.
- Driver steering torque listed in 1.3 as an ECU baseline.
- Decision kept: (c) adapts `Cf/m`, `Cr/m`. `signal-mapping.md` still lists `m` as physically estimable from longitudinal signals.

## Changes from 0.5
- The real signal list arrived (`motion-signal-list.csv`). Names, units, rates and the derivation of every reference are in `signal-mapping.md`. No real log has arrived yet.
- Inputs and data files (1.3, 4.4) use the real column names. A new preprocessing step renames, converts units, resamples to 100 Hz and splits `ego` from `gt` (M12, FR-U8).
- `c0`, `c1` are optional, because they are not in the list. The camera-corrected observer is disabled without them, and R1 loses its camera mitigation on current data.
- `T_req` is no longer required for (d). The vehicle is steered by a steering robot, so EPS data is not hands-off `T_req` sweeps. Without `T_req`, (d) identifies from Steering motor torque to Steering wheel angle, and controller-interface latency cannot be identified.
- `T_EPS` now has a source: Steering motor torque.
- Steering wheel angle is the handwheel angle `δ_sw`. Road-wheel angle is `δ = δ_sw / i_s`.
- Ground truth is signals only. Reference parameter files, `T_driver_ref` and `hands_on_ref` are not provided by current data. These stay as optional inputs, which only the simulator writes today.
- Metrics now have three reference tiers: `Reference`, `Approximate reference`, `No reference`. Only `Reference` can show pass or fail. Bias `b_ax`, `b_ay`, bank and grade are approximate on real data.
- New output-error metrics validate parameters indirectly against gt signals.
- Road slope and Driver steering torque are shown as ECU baselines, never as references.
- New FR-U8 to FR-U12, FR-S7, AC-16 to AC-20, R18 to R24, and new open questions.
- Decisions kept: `m`, `lf`, `lr`, `i_s` stay required measured inputs for (a), although the current data does not provide them. (c) still estimates `Cf/m`, `Cr/m`. Whether `m` is observable longitudinally is an open question, not a change.
- PRD and `signal-mapping.md` text shortened. IDs, targets and decisions are unchanged.

## Changes from 0.4
- Part (c) adapts `Cf/m` and `Cr/m` (N/rad/kg) and outputs `K_us`. It does not estimate `m`, `Cf` or `Cr`, because `m` cannot be separated from `Cf`, `Cr` online with the production sensors. See the decision in Section 5, (c).
- AC-06 and AC-07 are redefined on the ratios.
- New R16, R17: limits of holding `m`, `Iz/m`, `lf`, `lr` at nominal online.
- Parameters named only in words now have symbols, defined in `problem-definition.md`: `φ_b`, `θ_g`, `b_r`, `b_ax`, `b_ay`, `i_s`, `J_c`, `B_c`, `T_fric`, `k_tb`, `τ_d`, `f_bw`, `δ_rate`, `k_arm`, `B_arm`, `τ_arm`. CSV column and row names do not change.

## Changes from 0.3
- Steering ratio is now a required measured row. It needs no special sensor: it comes from the steering supplier's data or from turn plates / the wheel-alignment rig every car passes at end of line, and a static value is enough for L2 lane keeping, where steering angles are small. `Iz` is the only optional row.
- New AC-15: a missing required row in the measured file gives an error naming the row, and blocks the run.
- New FR-A6 (P1): optional, unscored steering ratio consistency check from a low-speed circle.
- New R15: variable-ratio racks and steering compliance under load.

## Changes from 0.2
- In part (a), `m`, `lf`, `lr` are no longer estimated. They are a required measured upload, an input to the fit, and are never scored. From lateral data alone `m` and `Cf`, `Cr` cannot be separated (only ratios such as `Cf/m` are observable), so they must come from measurement.
- `Iz` and steering ratio are optional measured rows: treated like `m` if present in the measured file, estimated and scored if absent.
- `Cf0`, `Cr0`, `K_us` are always estimated and scored.
- The fixed-priors option is removed.

## Changes from 0.1
- The UI no longer simulates. All data enters the UI as uploaded CSV files.
- The nonlinear simulator (M10) becomes a separate script that writes the same file format as a test vehicle: production signals plus reference signals and reference parameters.
- "Ground truth" is renamed "Reference" in the UI and the metrics.
- The UI has one sidebar per workflow: (a) nominal, (d) EPS, and (b)(c)(e) online. Each sidebar has its own Run.
- Optional reference columns and files are added, so accuracy can be scored on real logs as well as simulator output.
- `m`, `lf`, `lr` can be used as fixed priors from axle weighing, and are then not scored.
