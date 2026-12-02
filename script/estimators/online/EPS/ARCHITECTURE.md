# Online EPS architecture (d)

```mermaid
flowchart LR
    LOG["drive segments"] --> PTS["points.py<br/>a_lat, u, gates"]
    PTS --> BK["buckets.py<br/>ring buffer per bucket"]
    BK --> TLS["tls.py<br/>line fit"]
    TLS --> LR["learner.py<br/>clamp to prior band"]
    ISO["ISO logs"] --> PTS2["points.py"] --> PRI["prior.py<br/>same TLS"] --> LR
    LR --> WR["writers.py"]
```

## Each sample

1. **Point.** Cornering `a_lat` = speed × yaw rate, minus the roll part if roll is logged. Torque `u` = `T_req` (or `T_EPS`) ÷ `t_max`, optionally taken `lag` seconds earlier.
2. **Gates.** Keep the point only if: fast enough (`v_min`), steering wheel not turning fast (`steer_rate_max`), and driver not steering (`T_sens`, and `T_driver_ecu` if present). A driver's hand, not the command, would explain the motion.
3. **Bucket.** Store it in its cornering bucket (left/right × straight/mild/sharp). Each bucket is a ring buffer, so long straight driving cannot swamp the fit.
4. **Fit** (at most once per `fit_period`), once every bucket and the total have enough points. Fit a straight line through the cloud with Total Least Squares: both axes are noisy, so it takes the line closest to the points perpendicularly. `K_lat` = 1 ÷ slope. `u_fr` = `friction_factor` × how thick the cloud is around the line.
5. **Clamp** to ±`sanity_band` around the offline values. Not enough points yet → keep the old values. A non-positive offline value (torque falling as cornering grows: a failed fit, not a car property) is ignored, so it never becomes a start value or a band. The raw fit is kept next to the clamped value (`K_lat_fit`, `u_fr_fit`).

## Batch prior

`prior.py` pools the ISO logs (step, sweep, ramp), applies the same gates and the same TLS function. No buckets: the tests are short and planned.

## What K_lat is, and is not

`K_lat` is not an EPS parameter. It lumps EPS, steering column, tyres and car into one number. Much simpler than the offline column model (`J_c`, `B_c`, `k_tb`, ...), but it depends on speed and on the road, and it says nothing about column dynamics.

## Known effects

- **Friction tilts the line.** The friction step makes the cloud steeper near zero, so `K_lat` reads somewhat low. openpilot has the same property.
- **Simulator:** open-loop EPS torque is computed from the steering angle alone (no tyre aligning torque). On open-loop logs, torque does not map to cornering, so `K_lat` from step / sweep / circle disagrees with closed-loop driving. See [../evaluate/RESULTS.md](../evaluate/RESULTS.md).

## Files

| File | Job |
| --- | --- |
| `run.py` | Connects the others |
| `inputs.py` | Read logs and prior file; pick `T_req` or `T_EPS` |
| `config.py` | Every tunable value |
| `points.py` | Point and gate flags per sample |
| `buckets.py` | Ring buffers by cornering |
| `tls.py` | TLS line, `K_lat`/`u_fr`, feed-forward law |
| `learner.py` | Online loop |
| `prior.py` | Batch prior |
| `writers.py` | Output files |
