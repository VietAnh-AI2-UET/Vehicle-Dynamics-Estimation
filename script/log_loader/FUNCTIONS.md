# Log Loader functions (M12)

Main entry points. Helpers starting with `_` are private. Tests: `tests/test_log_loader.py`.

## Call order

```
python -m script.log_loader
└── run.run
    ├── run.load                 ← the UI calls this directly
    │   ├── reader.read_csv
    │   ├── convert.to_code_names, convert.to_si
    │   ├── resample.common_grid, resample.to_grid
    │   ├── reader.check_required      (with --for)
    │   ├── refs.from_gt               (with gt)
    │   └── refs.apply_truth           (with truth)
    └── writers.write_all
```

## Key types

| Type | Holds |
| --- | --- |
| `Log` (`run.py`) | `ego`, `gt`, `refs`, `tiers` of one cleaned log |
| `Table` (`reader.py`) | Column name → values; always has `t` |
| `Signal` (`signals.py`) | One raw signal's CSV name, code name, unit, rate |

## Key functions

| Function | Does |
| --- | --- |
| `run.load(ego, gt, truth, features)` | Whole pipeline in memory → `Log` |
| `run.run(...)` | Same, then writes files |
| `reader.read_csv(path)` | CSV → `Table` |
| `reader.check_required(ego, features)` | Error naming every missing column |
| `convert.to_code_names`, `convert.to_si` | Rename; convert units |
| `resample.to_grid(table, grid)` | Put columns on the 10 ms grid |
| `refs.from_gt(ego, gt)` | Build `_ref` columns |
| `refs.apply_truth(refs, tiers, truth)` | Truth replaces refs |
| `writers.write_all(out_dir, name, log)` | Write all files |
