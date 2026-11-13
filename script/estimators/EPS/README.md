# EPS identification (d), M7

Fits a steering column model offline from EPS test logs. Outputs `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d`, `f_bw`, `δ_rate`. (b)(e) use them as the EPS model.

## Run

```bash
python -m script.estimators.EPS \
    --step  <cleaned step ego csv> \
    --sweep <cleaned sine-sweep ego csv> \
    --ramp  <cleaned slow-ramp ego csv>
```

- Each log is optional. At least one is required.
- Logs are `ego` logs cleaned by M12. Columns in [FILE-FORMATS.md](FILE-FORMATS.md).
- Outputs go to `data/eps/`.

## What each log gives

| Log | Gives |
|---|---|
| Any | `J_c`, `B_c`, `k_tb`, `T_fric`, `τ_d` (column fit), `δ_rate` |
| Sine sweep | `f_bw` |

Step and slow ramp make the fit better: step for `τ_d` and `J_c`, slow ramp for `T_fric` and `k_tb`.

## `T_req` or not

- **`T_req` in every log:** the fit uses `T_req` as input. `τ_d` = request → angle.
- **Otherwise:** the fit uses `T_EPS`. `τ_d` = motor torque → angle only. Controller latency can't be identified (FR-U12).

Today's logs are robot-driven, so no `T_req`.

## Assumptions

- 1-mass column with Coulomb friction (roadmap fallback). 2-mass only if the fit fails AC-08.
- No assist map, no aligning torque (FR-D4, FR-D5 are P1).
- `gt` logs are never read. Scoring uses them afterwards.

## Tests

```bash
pytest tests/test_eps.py
```

A 1 ms synthetic column with known parameters. The fit recovers all five within 10 %, plus `f_bw` (AC-08).
