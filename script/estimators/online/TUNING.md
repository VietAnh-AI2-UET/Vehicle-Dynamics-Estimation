# Tuning parameters

Every threshold, bound and noise level of online (a) and (d). Defaults are first guesses, checked on simulator data only.

- Override any of them with a JSON file: `--config tune.json`, e.g. `{"v_min": 7.0, "ay_max": 3.5}`.
- This file is generated from the config classes (`nominal/config.py`, `EPS/config.py`). Edit the code, then regenerate (bottom of this page).

## Online (a) — nominal/config.py

| Name | Default | Unit | Meaning and effect |
| --- | --- | --- | --- |
| `v_min` | `5.0` | m/s | Learn only at or above this speed. Below it the model is unreliable and k, i_s, delta_off are held. Higher: safer, but less data at low speed where i_s is easiest to learn. |
| `ay_max` | `4.0` | m/s² | Learn only while \|a_y\| is at or below this. Above it the tyres leave their linear range and k would fall for the wrong reason. Higher: more data, more bias from non-linear tyres. |
| `ay_min_shape` | `0.5` | m/s² | k and i_s learn only while \|a_y\| is at or above this; below it only delta_off learns. Straight road says almost nothing about k and i_s, but road bank and noise would still drag them. Higher: k and i_s safer, learn from less data. |
| `yaw_bias_from_standstill` | `True` | - | Average the yaw rate while standing still and subtract it as the gyro offset. Off: give the offset from M2, or it ends up in delta_off. |
| `standstill_v` | `0.1` | m/s | Speed below which the car counts as standing still (for the gyro offset). |
| `k_tbar` | `0.0` | Nm/rad | Torsion-bar stiffness. When > 0, the steering angle is corrected by the bar twist: angle − T_sens / k_tbar, because the angle sensor sits on the wheel side of the bar while the road wheels follow the column side. 0 = off. Matters when the driver holds the wheel (≈ −10 % on k in the simulator's lane_keep). |
| `k_min` | `0.5` | - | Lowest allowed tyre-grip scale k. Stops a bad stretch of data from collapsing grip. |
| `k_max` | `2.0` | - | Highest allowed tyre-grip scale k. |
| `i_s_band` | `0.5` | - | i_s may move at most this fraction away from the measured i_s0 (0.5 = ±50 %). Lower: safer, but a wrong i_s0 can no longer be fully corrected. |
| `delta_off_max` | `0.1` | rad | Largest allowed steering-angle offset, either side. |
| `use_ay` | `False` | - | Also use lateral acceleration as a second measurement. Helps separate k from i_s, but a_y carries road bank and sensor offset that the model does not know about. |
| `sigma_r` | `0.01` | rad/s | Trust in the yaw-rate measurement (std). Lower: parameters react faster to yaw-rate error, and to noise and model error too. |
| `sigma_ay` | `0.3` | m/s² | Trust in the lateral-acceleration measurement (std), only with use_ay. |
| `q_vy` | `0.05` | m/s/√s | How much vy may wander away from the model per second (std per √s). Absorbs model error. Higher: error is blamed on the state, parameters learn slower. |
| `q_r` | `0.02` | rad/s/√s | Same as q_vy for yaw rate. |
| `q_k` | `0.002` | 1/√s | How fast k may change by itself (std per √s). Higher: tracks change faster, noisier estimate. |
| `q_i_s` | `0.02` | 1/√s | How fast i_s may change by itself (std per √s). |
| `q_delta_off` | `0.0002` | rad/√s | How fast delta_off may change by itself (std per √s). |
| `p0_vy` | `0.5` | m/s | Starting uncertainty of vy (std), also used at each segment start. |
| `p0_r` | `0.05` | rad/s | Starting uncertainty of r (std), also used at each segment start. |
| `p0_k` | `0.3` | - | Starting uncertainty of k (std). Higher: the first data moves k more. |
| `p0_i_s` | `0.15` | - | Starting uncertainty of i_s as a fraction of i_s0 (std). |
| `p0_delta_off` | `0.03` | rad | Starting uncertainty of delta_off (std). |
| `conv_rel_std` | `0.02` | - | Summary only: k and i_s count as converged once std / value stays below this. |
| `conv_std_delta_off` | `0.002` | rad | Summary only: delta_off counts as converged once its std stays below this. |

## Online (d) — EPS/config.py

| Name | Default | Unit | Meaning and effect |
| --- | --- | --- | --- |
| `t_max` | `10.0` | Nm | Largest torque the controller may command; normalises torque to u = T / t_max. Set per car. Changing it rescales K_lat and u_fr but not the fit quality. |
| `v_min` | `15.0` | m/s | Use a sample only at or above this speed. K_lat changes with speed, so mixing speeds blurs the fit. Lower: more data, blurrier line. |
| `t_sens_max` | `1.0` | Nm | Driver gate: drop a sample when \|torsion-bar torque\| is above this, because then the driver, not the command, explains the motion. Lower: cleaner data, fewer points. |
| `t_driver_max` | `1.0` | Nm | Driver gate: drop a sample when \|ECU driver torque\| is above this (only if the log has it). |
| `steer_rate_max` | `0.5` | rad/s | Quasi-steady gate: drop a sample when the steering wheel turns faster than this. While it turns fast, column inertia, damping and delay dominate the torque, so u no longer maps to a_lat (the cloud becomes an ellipse). Lower: thinner cloud, fewer points. |
| `lag` | `0.0` | s | Pair the torque from this long ago with today's lateral acceleration, to cover the delay from torque to cornering. Wrong value thickens the cloud and inflates u_fr. |
| `bucket_bounds` | `[-3.0, -1.5, -0.5, -0.3, 0.0, 0.3, 0.5, 1.5, 3.0]` | m/s² | Lateral-acceleration edges of the buckets (left/right × straight-ish/mild/medium/sharp). Samples outside the outer edges are dropped. Buckets stop straight driving from swamping the fit; the 1.5 edge stops one long steady curve from overwriting every sharp point. Every bucket must fill, so more buckets: later first fit. |
| `bucket_max_points` | `4000` | - | Ring-buffer size per bucket; the oldest point is replaced. Too small and one long curve (a 60 s bend gives ~2200 points) replaces the whole bucket. Higher: steadier fit, slower to follow change. |
| `bucket_min_points` | `100` | - | Each bucket needs at least this many points before a fit. Higher: safer fit, later first fit. |
| `min_points_total` | `4000` | - | All buckets together need at least this many points before a fit (≈ 40 s of accepted data at 100 Hz). Higher: safer fit, later first fit. |
| `fit_period` | `1.0` | s | Refit at most this often. Lower: quicker updates, more CPU. |
| `friction_factor` | `1.5` | - | u_fr = this × spread of the cloud around the line (in u units). Higher: more friction feed-forward. |
| `sanity_band` | `0.3` | - | Online K_lat and u_fr stay within ±this fraction of the offline values K_lat0, u_fr0. |
| `u_scale` | `1.0` | - | u is multiplied by this before the TLS fit and divided back after. TLS assumes equal noise on both axes; raise it when u is much less noisy than a_lat (in their own units). |

## Regenerate

```bash
python - <<'PY'
from script.estimators.online.common.config import tuning_markdown
from script.estimators.online.nominal.config import NominalOnlineConfig
from script.estimators.online.EPS.config import EpsOnlineConfig
print(tuning_markdown(NominalOnlineConfig, "Online (a) — nominal/config.py"))
print(tuning_markdown(EpsOnlineConfig, "Online (d) — EPS/config.py"))
PY
```
