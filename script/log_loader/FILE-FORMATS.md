# Log Loader file formats (M12)

```
IN                       OUT (data/clean/)
<name>-ego.csv ───┐   ┌─► <name>-ego.csv        estimators read this
<name>-gt.csv ────┼─► ┼─► <name>-gt.csv         scoring
<name>-sim-truth ─┘   ├─► <name>-refs.csv       scoring
                      └─► <name>-ref-tiers.csv  scoring
```

Only `ego` is required. `gt` and refs appear only when there is something to make them from.

## Input: raw `ego` / `gt`

- CSV with a header row and time `t` in seconds.
- Column names exactly as in `data/motion-signal-list.csv` (quote names with commas).
- Vehicle units (km/h, deg, %). Rates mix 25/50/100 Hz.
- Unknown columns are ignored; "Target …" columns dropped.
- Cells must be numbers or empty. Anything else stops the run.

## Input: simulator truth

`t` + any `_ref` column, already in SI.

## Output

| File | Content |
| --- | --- |
| `<name>-ego.csv`, `<name>-gt.csv` | Code names (`v`, `a_y`, `gt_vy`, …), SI, same 10 ms grid. Empty = missing or gap |
| `<name>-refs.csv` | `t` + `_ref` columns (see signal-mapping section 3) |
| `<name>-ref-tiers.csv` | `column,tier` — `Reference` or `Approximate reference` |
