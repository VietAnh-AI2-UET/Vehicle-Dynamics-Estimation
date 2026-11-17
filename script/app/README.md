# UI, M11

Local Dash app (PRD §4.5). Upload CSV files, press Run, see plots and tables.

## Run

```bash
pip install -r requirements.txt
python -m script.app            # then open http://localhost:8050
```

## Units

Plots and tables show SI (rad, rad/s, s), the same as the estimators. No degree conversion yet.

## Tests

```bash
pytest tests/test_app.py
```

Run (a) on a real simulator circle, Run (d) on raw-format EPS logs, Run online on the simulator circle, the table rules, and one Run (a) and one Run online sent over HTTP to the real Dash server.
