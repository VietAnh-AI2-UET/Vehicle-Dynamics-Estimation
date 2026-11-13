# Log Loader file formats, M12

```
INPUT (raw)                          OUTPUT (data/clean/)
<name>-ego.csv ───────┐          ┌──► <name>-ego.csv         estimators read this
<name>-gt.csv ────────┼─► M12 ───┼──► <name>-gt.csv          scoring
<name>-sim-truth.csv ─┘          ├──► <name>-refs.csv        scoring
                                 └──► <name>-ref-tiers.csv   scoring
```

Only the ego input is required. gt outputs appear only with a gt input; refs only with gt or truth.

## Input: raw ego / gt csv

- Wide csv, header row, `t` in seconds.
- Column names exactly as in `data/motion-signal-list.csv`. Names with a comma are quoted.
- Vehicle units (km/h, deg, %, …). Mixed rates 25/50/100 Hz: slow signals held or empty between samples.
- Unknown columns are ignored. `Target …` columns are dropped. `c0`, `c1`, `T_req` are kept (ego).
- Every cell is a number, `NaN` or empty. Anything else stops the run, naming the column.
- With `--for`, a required column that is missing or all NaN stops the run.
- The simulator writes exactly this (`script/sim/FILE-FORMATS.md`).

## Input: simulator truth csv

- `t` + any `_ref` column of `refs.py`, already SI. Simulator only.
- Unknown columns warn and are skipped.

## Output: `<name>-ego.csv`, `<name>-gt.csv`

```
t,v,a_y,r,delta_sw,...
0.00,16.67,0.81,0.0523,0.7854,...
```

- Code names (`v`, `a_y`, `delta_sw`, `gt_vy`, …), SI units, 10 ms grid, same `t` in both.
- Name, unit, conversion of every column: `docs/signal-mapping.md` section 2.
- NaN (empty cell) = missing in the raw log, or inside a gap > 0.2 s.

## Output: `<name>-refs.csv`

```
t,vy_ref,beta_ref,r_ref,b_r_ref,...
0.00,0.12,0.0072,0.0523,0.0052,...
```

- `t` + `_ref` columns, SI, same grid. Derivation: `docs/signal-mapping.md` section 3.

## Output: `<name>-ref-tiers.csv`

```
column,tier
vy_ref,Reference
bank_ref,Approximate reference
```

- One row per column of `<name>-refs.csv`. Truth columns are always `Reference`.

Values in the examples are placeholders.
