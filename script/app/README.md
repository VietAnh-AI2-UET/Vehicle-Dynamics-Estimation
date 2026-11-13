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
| (b) (c) (e) | — | Placeholder tab, not linked yet |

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

Run (a) on a real simulator circle, Run (d) on raw-format EPS logs, the table rules, and one Run (a) sent over HTTP to the real Dash server.
