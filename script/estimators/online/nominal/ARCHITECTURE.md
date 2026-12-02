# Online nominal architecture (a)

```mermaid
flowchart LR
    IN["measured + nominal set<br/>+ drive segments"] --> INP["inputs.py"]
    INP --> PRI["prior.py<br/>fixed values, start values"]
    PRI --> EKF["ekf.py<br/>one sample at a time"]
    INP --> TR["trace.py<br/>feed samples, summarise"]
    EKF <--> TR
    EKF <--> BI["nominal/bicycle.py<br/>(offline model, reused)"]
    TR --> WR["writers.py"] --> OUT["data/online/nominal/"]
```

## Each 10 ms sample

1. **Gyro offset.** Standing still → add the yaw rate to the offset average. Remove the offset from the yaw rate.
2. **Gates.** Too slow (`v_min`) or cornering too hard (`ay_max`) → learn nothing this sample. Below a small cornering level (`ay_min_shape`) → only `delta_off` may learn.
3. **Predict.** Run the offline bicycle model one step with the current `k`, `i_s`, `delta_off`. Steering is interpolated between the last and this sample.
4. **Correct.** Compare predicted and measured yaw rate. Move each value by how much it explains the gap and how unsure it is (Kalman gain). Optionally use lateral acceleration too.
5. **Clamp.** `k` in `[k_min, k_max]`, `i_s` within ±`i_s_band` of the measured value, `delta_off` within ±`delta_off_max`.

Too slow → `vy` and `r` restart from the measurement. A new segment does the same. Learned values are never reset.

## What each parameter needs

| Parameter | How it bends the yaw rate | Learns best when |
| --- | --- | --- |
| `delta_off` | Same shift at any steering angle | Driving straight |
| `i_s` | Grows with steering angle | Cornering, low speed |
| `k` | Grows with speed squared | Cornering, high speed |

- One speed only: `k` and `i_s` look alike. The drive needs several speeds.
- The front/rear grip ratio stays at the prior's ratio. A prior with a wrong ratio gives a wrong `K_us`; `k` cannot fix that.
- No roll in the log: road bank looks like a steering offset.

## Files

| File | Job |
| --- | --- |
| `run.py` | Connects the others |
| `inputs.py` | Read measured file, nominal set, drive logs |
| `prior.py` | Pick fixed values and start values |
| `config.py` | Every tunable value |
| `ekf.py` | The filter |
| `trace.py` | Feed the drive to the filter; summary and settle times |
| `writers.py` | Output files |

## Same model as offline (a)

`ekf.py` calls `nominal/bicycle.derivatives` for the prediction, so both modules share one sign convention. The filter's own Jacobian is written out by hand (C-friendly) and a test checks it against finite differences.
