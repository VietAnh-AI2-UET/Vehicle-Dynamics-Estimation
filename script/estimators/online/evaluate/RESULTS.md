# Results on simulator data

Run on 2026-12-02 with default tuning (`python -m script.estimators.online.evaluate`). Truth: `Cf0` = 80 000, `Cr0` = 90 000 N/rad, `Iz` = 2800 kg·m², `i_s` = 15, `K_us` = 0.00381 rad/(m/s²). Settle = error stays within ±5 %.

## (a) Offline baseline (ISO: circle + step + sweep)

| | Offline | Error |
| --- | --- | --- |
| `Cf0` | 77 540 | −3.1 % |
| `Cr0` | 87 650 | −2.6 % |
| `Iz` | 2679 | −4.3 % |
| `K_us` | 0.00414 | +8.6 % |

These are the online prior (`Iz` stays fixed).

## (a) Online on the normal drive (+0.03 rad steering offset injected)

| Run | `Cf` | `Cr` | `i_s` | `delta_off` | `K_us` | Settle `Cf` / `i_s` |
| --- | --- | --- | --- | --- | --- | --- |
| Default | −11.3 % | −10.9 % | −3.9 % | +0.0039 rad | +13.8 % | never / 171 s |
| Start `i_s0` +10 % | −11.3 % | −10.9 % | −3.8 % | +0.0039 rad | +13.8 % | never / 171 s |
| Twist correction (`k_tbar` known) | **−4.8 %** | **−4.3 %** | **−1.1 %** | **+0.0002 rad** | **+6.0 %** | 93 s / 92 s |

- Gyro offset learned at standstill: 0.005236 rad/s (truth 0.00524).
- A wrong start `i_s0` (+10 %) is fully corrected: same end values as the default run.
- The default run is pulled low by `lane_keep`, where the driver holds the wheel and the torsion bar twists. Correcting the twist removes most of the error.
- Remaining ≈ −5 % on `k`: non-linear tyres in the simulator (linear model).
- `delta_off` settles on 0.030 on the straight within ≈ 15 s, then drifts by +0.004 rad when road bank starts (no roll signal).
- Wobble after settling: `Cf` ≈ 1000 N/rad, `i_s` ≈ 0.1.

## (a) Which scenario teaches which parameter

Each scenario alone, every parameter started wrong (`Cf0` +20 %, `i_s0` +10 %, offset 0.03 rad not known).

| Scenario | `k` (Cf) | `i_s` | `delta_off` |
| --- | --- | --- | --- |
| straight | no (frozen, no cornering) | no (frozen) | yes, partly (bank) |
| circle | yes | no (one path, `k`/`i_s` mixed) | no |
| step_steer | yes | yes | yes |
| sine_sweep | yes | yes | yes |
| lane_keep | no (torsion-bar twist) | yes | yes |
| driver_override | yes | yes | yes |

Matches the design table: straight → offset only; one steady path (circle) cannot split `k` from `i_s`.

## (a) Wrong stiffness prior (with twist correction)

| Prior | Final `k` | `Cf` | `Cr` | `K_us` |
| --- | --- | --- | --- | --- |
| both × 0.8 | 1.19 | −5.1 % | −5.1 % | +5.3 % |
| both × 1.2 | 0.79 | −5.4 % | −5.4 % | +5.7 % |
| `Cf0` × 1.2, `Cr0` × 0.8 | 0.72 | −14 % | −42 % | −100 % |
| `Cf0` × 0.8, `Cr0` × 1.2 | 1.61 | +28 % | +93 % | +30 % |

- Same-ratio error: fully absorbed by `k` (same result as a correct prior).
- Different-ratio error: `k` cannot fix it; `K_us` is badly wrong. The first case lands exactly on `K_us` = 0 because 1.2/0.8 cancels the axle distances. The prior's front/rear ratio must come from offline (a).

## (d) Results

| Case | Points | `K_lat` | `u_fr` |
| --- | --- | --- | --- |
| Batch prior: step + sweep + ramp | 1479 | −57 → **rejected** (≤ 0), no prior | — |
| step alone | 777 | 28.0 | 0.054 |
| sine sweep alone | 702 | −50 → rejected | — |
| slow ramp alone | 0 (2.8 m/s, speed gate) | — | — |
| circle alone | 734 | 67 | 0.003 |
| lane_keep alone | 1276 | 6.3 | 0.084 |
| driver_override alone | 1615 | 9.5 | 0.077 |
| Online, normal drive (rejected prior → no band) | 8082 | **10.15** | **0.078** (first fit at 195 s) |
| Reference: same gates + TLS on clean simulator signals of the normal drive | 5535 | 10.95 | 0.106 |
| Online, closed-loop drive, no prior, 1500-point minimum | 5782 | **6.8** | **0.088** (first fit at 42 s) |
| driver_override, driver gate on | 1662 | 8.2 | 0.079 |
| driver_override, driver gate off | 2417 | 9.9 | 0.151 |

- **The simulator has no single `K_lat`.** Open-loop EPS torque is computed from the steering angle alone (no tyre aligning torque), so on step / sweep / circle, torque does not follow cornering. The sweep cloud is an ellipse even after the steering-rate gate. Only the closed-loop logs give a consistent value (6–9).
- Consequence: the batch prior from ISO logs is unusable in this simulator. A first version let the ±30 % band lock the online value to it (K_lat = −40); now a non-positive prior is rejected and never becomes a start value or a band. Online vs the clean-signal reference: K_lat −7.3 %, u_fr −26 %. On a real car (aligning torque present) the ISO prior should be usable; to check on real data.
- With default tuning (4000 points), the closed-loop logs alone never fit: about 2900 accepted points in 72 s. The 1500-point setting above is a tuning experiment.
- **Driver gate matters:** without it, `u_fr` doubles (0.079 → 0.151) and `K_lat` shifts by +20 %.
- Feed-forward check on closed-loop points: RMS error in `u` 0.126 with the online values (the batch prior is rejected, so there is nothing to compare).

## To confirm on real data

- `T_req` and roll are not logged; `u` uses `T_EPS` and the road is assumed flat.
- Whether the angle sensor sits on the wheel side of the torsion bar (then the twist correction applies).
- `t_max` = 10 Nm is a placeholder.
