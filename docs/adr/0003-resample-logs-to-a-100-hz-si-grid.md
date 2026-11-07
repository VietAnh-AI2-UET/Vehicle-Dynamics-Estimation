# 3. Resample logs to a 100 Hz SI grid and keep dropouts as NaN

## Context

- Raw signals arrive at 25, 50 or 100 Hz in vehicle units such as km/h, deg and rpm (`docs/motion-signal-list.csv`).
- The online estimator runs on a 10 ms cycle (PRD 1.4).
- Not every signal can be interpolated:
  - Averaging flags, states and counters gives values that never existed.
  - Interpolating yaw across ±180° sweeps through every heading.
  - Filling a long gap would hide a dropout.

## Decision

- `load_log` converts every listed signal to SI and puts it on one grid with a 10 ms step (`DT_S`).
- Continuous signals use linear interpolation. Units in `HOLD_UNITS` (`flag`, `state`, `count`) hold their last value. `gt_yaw` is unwrapped first.
- A gap longer than 0.2 s between samples (`MAX_GAP_S`) stays NaN. Nothing is extrapolated past either end of a signal.

TODO: confirm rationale for 0.2 s. The code gives the slowest signal as 40 ms but does not say why the limit is 200 ms.

## Consequences

- Downstream code sees one time base and one unit system. All frames share the index `t`.
- Downstream code must handle NaN.
- Resampling adds no information. A 50 Hz signal still resolves only 20 ms, which limits timing accuracy (PRD R24).
- `c0`, `c1` and `T_req` are interpolated without unit conversion, because they are not in the signal list and have no listed unit.
