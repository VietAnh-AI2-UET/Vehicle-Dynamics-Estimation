# UI, M11

Local Dash app (PRD §4.5). Upload CSV files, press Run, see plots and tables. It runs our Python modules directly: no simulation, no server beyond your machine.

## Run

```bash
pip install -r requirements.txt
python -m script.app            # then open http://localhost:8050
```

`--port 8051` to change the port, `--debug` to auto-reload on code changes.

## What is linked

| Tab | Runs | Status |
|---|---|---|
| (a) Nominal | M12 → `nominal.run.identify` | Linked |
| (d) EPS | M12 → `EPS.run.identify` | Linked |
| (b) (c) (e) | Sidebar O → `vde.online_pipeline.OnlinePipeline` (Member B), one Run for all three | Linked, see limits below |

### Online limits (Member B pipeline as of this link)

- **ego log:** only the raw simulator ego export (t + 42 columns, 10 ms grid). Member B's adapter reads it directly to keep sample times; other logs are rejected with a clear error.
- **(b):** `β`, `v_y`, `r`, `b_r`. `φ_b`, `θ_g`, `b_ax`, `b_ay` show "Not estimated". A log that starts moving starts M3 without a standstill seed.
- **(c):** the gate needs an approved `a_y` correction (FR-C4) that raw logs don't carry, so it stays closed and `Cf/m`, `Cr/m` stay at the start values (not scored).
- **(e):** the simulator writes NaN torques and no driver actor is declared, so `T_driver` and hands-on stay unknown.
- **Start values:** nominal set from the last Run (a) (needs step-steer or sine sweep for `Cf0`, `Cr0`), or the override upload.

Not yet: Reset, Export buttons.

## `ui/` vs `script/app/`

- `ui/` is the static mock: the agreed look. Keep it as the reference.
- `script/app/` is the real app. It copies the mock's layout and CSS.
- `assets/styles.css` = `ui/styles.css` minus the `:checked` / `:focus-visible` state rules, plus a short Dash block at the end. Change the mock's look → copy again and drop those rules.

## Units

Plots and tables show SI (rad, rad/s, s), the same as the estimators. No degree conversion yet.

## Tests

```bash
pytest tests/test_app.py
```

Run (a) on a real simulator circle, Run (d) on raw-format EPS logs, Run online on the simulator circle, the table rules, and one Run (a) and one Run online sent over HTTP to the real Dash server.
