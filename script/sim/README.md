# Simulator (M10)

Generates synthetic test-vehicle logs for the Vehicle Dynamics Estimation prototype. The UI does not simulate anything; it only loads the files written here.

## Run

```bash
python -m script.sim script/sim/configs/circle.yaml
```

Scenarios in `configs/`:

| Config | Test | Driving input |
|---|---|---|
| `straight.yaml` | Straight line | Zero steering, standstill then speed ramp |
| `circle.yaml` | ISO 4138 constant radius | Path controller holds 100 m, speed ramps 20 → 80 km/h |
| `step_steer.yaml` | ISO 7401 step-steer | 80 km/h, 400 °/s ramp to the angle for 4 m/s², hold 4 s, back to 0 |
| `sine_sweep.yaml` | ISO 7401 sine sweep | 80 km/h, linear chirp 0.2 → 2 Hz over 40 s, amplitude for 4 m/s² |

Files are written to `data/sim/circle/`:

```
circle-ego.csv            what the ECU sees (estimators read only this)
circle-gt.csv             reference instrument signals
circle-sim-truth.csv      answers for scoring (simulator only)
vehicle-measured.csv      m, lf, lr, steering_ratio → tab (a) input
vehicle-reference.csv     Cf0, Cr0, Iz, K_us → tab (a) scoring
```

Same config and seed always give identical files.

## Make a new scenario

1. Copy `configs/circle.yaml` and change `scenario` (driving input) and `sensors` (noise).
2. Copy `configs/circle-disturbance.csv` and list the change points, for example a 2° bank from t = 30 s:

   ```
   t,bank_deg,grade_pct,b_r_degs,b_ax,b_ay,Cf_scale,Cr_scale,m_add_kg,T_hands_Nm
   0.0,0.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
   30.0,2.0,0.0,0.3,0.02,0.05,1.0,1.0,0,0
   ```

3. Change the vehicle in `configs/vehicle-true.csv` only if you want a different car.

Start each closed-loop scenario (`straight`, `circle`) with a few seconds at standstill, so bias removal has data to work with. Step-steer and sine sweep run at constant speed from t = 0 (ISO 7401) and start with `t_start` seconds of straight driving instead.

## ego, gt and sim-truth

Think of weighing a person:

- **ego** = home scale, slightly off (61.5 kg).
- **gt** = hospital scale, accurate but the person wears clothes (61.0 kg).
- **sim-truth** = the body alone (60.0 kg), known only because we created the person.

See `ARCHITECTURE.md` for the module layout and data flow.
