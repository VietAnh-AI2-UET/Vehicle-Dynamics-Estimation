# UI

Local Dash app: upload CSV files, run estimation, inspect plots and tables.

## Run

```bash
pip install -r requirements.txt
python -m script.app             # http://localhost:8050
```

## Units

Runtime values use SI. State plots show angles in degrees and yaw/gyro bias in
degrees/s. Acceleration uses m/s?; source, target and expiry times use seconds.

## Tests

```bash
python -m pytest tests/test_app.py tests/test_integrated_state_b.py tests/test_online_runtime_release.py
```
