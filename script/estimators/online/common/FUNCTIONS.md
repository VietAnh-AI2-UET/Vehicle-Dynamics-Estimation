# Online common functions

| Function | Does |
| --- | --- |
| `limits.clamp(x, lo, hi)` | Keep `x` inside the bounds |
| `limits.band(center, fraction)` | Bounds `center` ± fraction, ordered |
| `config.tunable(default, doc, unit)` | Declare a tunable field |
| `config.load(cls, path)` | Defaults, then JSON values; unknown names fail |
| `config.tuning_rows(cls)`, `config.tuning_markdown(cls, title)` | Tuning table |
| `reader.read_columns(path, required, optional)` | Columns from a cleaned csv |
| `reader.check_columns(table, required, name)` | Missing or NaN column → error naming it |
