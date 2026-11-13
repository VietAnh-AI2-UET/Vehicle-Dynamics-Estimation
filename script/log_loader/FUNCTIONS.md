# Log Loader functions, M12

Every class and function in `script/log_loader/`. `_name` = private to its file. Tests: `tests/test_log_loader.py`.

## Call order

```
__main__.main
└── run.run
    ├── run.load                       (the UI calls this directly)
    │   ├── reader.read_csv  ×1–3
    │   ├── convert.to_code_names      ego, gt
    │   ├── convert.to_si              ego, gt
    │   ├── resample.common_grid
    │   ├── resample.to_grid           ego, gt, truth
    │   ├── reader.check_required      if --for
    │   ├── refs.from_gt               if gt
    │   └── refs.apply_truth           if truth
    └── writers.write_all              → data/clean/<name>-*.csv
```

## Types

| Type | File | Holds |
|---|---|---|
| `Signal` | `signals.py` | `source`, `csv_name`, `name`, `unit`, `rate_hz` of one raw signal |
| `Table` | `reader.py` | `dict[str, np.ndarray]`, column → values, always has `t` |
| `Log` | `run.py` | `ego`, `gt`, `refs`, `tiers` of one cleaned log |

## Constants

| Constant | File | Meaning |
|---|---|---|
| `SIGNALS`, `BY_CSV_NAME`, `BY_NAME` | `signals.py` | The signal table, keyed by CSV name and by code name |
| `OUT_OF_SCOPE` | `signals.py` | `Target …` signals, dropped |
| `OPTIONAL_EGO` | `signals.py` | `c0`, `c1`, `T_req`, kept if present |
| `SCALE_TO_SI`, `PERCENT_ANGLE` | `signals.py` | Unit conversions |
| `HOLD_UNITS`, `UNWRAP` | `signals.py` | Resampling exceptions |
| `REQUIRED_EGO` | `signals.py` | ego columns each feature (a)–(e) needs |
| `DT_S`, `MAX_GAP_S` | `resample.py` | 0.01 s grid; gaps above 0.2 s stay NaN |
| `HOLD_REFS` | `resample.py` | Truth flags that hold (`hands_on_ref`) |
| `MIN_VX_FOR_BETA`, `REF_TIERS`, `TRUTH_ONLY` | `refs.py` | `beta_ref` speed floor; tier per ref; truth-only refs |
| `DEFAULT_OUT_DIR` | `run.py` | `data/clean` |

## Functions

### `__main__.py`

| Function | Does |
|---|---|
| `parse_args(argv)` | Reads `--ego`, `--gt`, `--truth`, `--for`, `--out` |
| `main(argv)` | Runs M12 from the CLI, returns exit code |

### `run.py`

| Function | Does |
|---|---|
| `run(ego_path, gt_path, truth_path, features, out_dir)` | Load, then write. Returns written paths |
| `load(ego_path, gt_path, truth_path, features)` | Full pipeline into memory → `Log` |
| `log_name(ego_path)` | `circle-ego.csv` → `circle` |

### `reader.py`

| Function | Does |
|---|---|
| `read_csv(path)` | Wide csv → `Table`, empty cell → NaN, non-numeric cell → error naming the column |
| `check_required(ego, features)` | Error naming every missing (or all-NaN) column per feature |

### `convert.py`

| Function | Does |
|---|---|
| `to_code_names(raw, source)` | Keep one source's known signals, rename; drop out-of-scope |
| `to_si(table)` | Apply `SCALE_TO_SI`, `atan(x/100)` for road slope |

### `resample.py`

| Function | Does |
|---|---|
| `make_grid(t_start, t_end)` | 10 ms grid |
| `common_grid(ego, gt)` | Grid over the overlap of ego and gt |
| `to_grid(table, grid)` | Every column onto the grid (linear / hold / unwrap, gaps NaN) |
| `_gap_mask(t_samples, grid)` | Grid points inside a gap > `MAX_GAP_S` |

### `refs.py`

| Function | Does |
|---|---|
| `from_gt(ego, gt)` | `_ref` columns per signal-mapping section 3 (`_RECIPES`, one line each); skips a ref whose source is missing |
| `_beta(gt)` | `atan(gt_vy / gt_vx)`, NaN below `MIN_VX_FOR_BETA` |
| `apply_truth(refs, tiers, truth)` | Truth replaces refs, tier `Reference`; warns on unknown columns |

### `writers.py`

| Function | Does |
|---|---|
| `write_all(out_dir, name, log)` | Writes every file, returns paths |
| `write_table(table, path)` | csv, `t` first, NaN as empty |
| `write_tiers(tiers, path)` | `<name>-ref-tiers.csv` |
