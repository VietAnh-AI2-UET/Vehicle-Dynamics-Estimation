# Online (a) and (d) architecture

```mermaid
flowchart LR
    EGO["cleaned ego log<br/>(one or more segments)"] --> NOM["nominal/<br/>EKF: k, i_s, delta_off"]
    MEAS["measured file<br/>+ offline nominal set"] --> NOM
    EGO --> EPS["EPS/<br/>buckets + TLS: K_lat, u_fr"]
    ISO["ISO logs<br/>step / sweep / ramp"] --> PRI["EPS/prior.py<br/>K_lat0, u_fr0"] --> EPS
    NOM --> OUT["data/online/"]
    EPS --> OUT
    REF["gt, sim truth,<br/>reference"] -.scoring only.-> EVAL["evaluate/"]
    NOM --> EVAL
    EPS --> EVAL
```

## Rules

Same as the offline modules:

- **`ego` only.** gt, sim truth and reference values are read only by `evaluate/`, after a run, for scoring.
- **Two entry points, same checks.** CLI reads files (`run.run`); the UI will call `run.identify` with cleaned tables.
- **Causal.** Every output at time t uses samples up to t only. A test checks this for (a).
- Only `writers.py` writes files; `run.py` only connects modules.
- Every threshold lives in one config dataclass per module ([TUNING.md](TUNING.md)).

## Why these designs

**(a) learns three numbers, not two stiffnesses.** One grip scale `k` multiplies both offline stiffnesses. Each of the three numbers leaves a different mark on yaw rate, so they can be told apart:

| Parameter | How it bends the yaw rate | Learns best when |
| --- | --- | --- |
| `delta_off` | Same shift at any steering angle | Driving straight |
| `i_s` | Grows with steering angle | Cornering, low speed |
| `k` | Grows with speed squared | Cornering, high speed |

- At one speed only, `k` and `i_s` look alike. The drive needs several speeds.
- The front/rear ratio always stays at the prior's ratio. A prior with the wrong ratio gives a wrong `K_us`, and `k` cannot fix it (see results).

**(d) learns one line, not a column model.** `K_lat` answers "how much torque for this much cornering?". It lumps EPS, steering, tyres and car into one number. Much simpler than the offline column model with `J_c`, `B_c`, `k_tb`, but it only holds for the speed range and road it was learned on, and it does not describe column dynamics.

## Found on simulator data, and handled

| Problem | Effect if ignored | Handling |
| --- | --- | --- |
| Gyro offset (0.3 °/s in the sim) | Learned as a steering offset of ≈ 1° | Averaged at standstill and removed (or given from M2) |
| Straight road with bank, no roll signal | `k`, `i_s` drift (k hit its 0.5 floor) | `k`, `i_s` learn only while cornering; `delta_off` still learns on straight |
| Holding the last steering sample | Half a sample of lag, `k` +6 % | Steering interpolated between samples, as in `bicycle.simulate` |
| Torsion-bar twist when the driver holds the wheel | `k` ≈ −10 % on `lane_keep` | Optional correction with `k_tbar` (off by default) |
| Fast steering in (d) | Torque/lateral-acceleration cloud becomes an ellipse | Steering-rate gate |
| Friction step in (d) | TLS line tilts, `K_lat` reads low | Not corrected; same as openpilot. Noted |

## Differences from openpilot

The openpilot source could not be downloaded from this machine, so this list comes from knowledge of the code, not a line-by-line check.

| Topic | openpilot | Here |
| --- | --- | --- |
| EKF states | Also the steering angle, a fast and a slow angle offset, road roll, speed | `vy`, `r`, `k`, `i_s`, `delta_off` only |
| Road roll | From the localizer | Not in the ego log; flat road assumed |
| Gyro offset | Removed upstream by the localizer | Standstill average, or given from M2 |
| Learning on straight road | Learns everything always | `k`, `i_s` frozen below a cornering threshold |
| (d) bucket axis | Buckets by steering command | Buckets by lateral acceleration (as asked) |
| (d) torque signal | Controller command | `T_req` if logged, else motor torque `T_EPS` |
| (d) friction | Factor × spread of the cloud | Same idea; spread measured along `u` |
| Saved state | Values persist between drives | Not yet: one run = one drive |

## Limits

- Ego has no roll and no `T_req`. Roll is taken as zero; (d) uses `T_EPS` and warns.
- Tyres are linear. Above `ay_max` learning stops; in between, non-linear tyres still pull `k` a few % low.
- The simulator's open-loop EPS torque has no tyre aligning torque, so on open-loop logs torque does not map to lateral acceleration. (d) only makes sense on closed-loop logs there. See [evaluate/RESULTS.md](evaluate/RESULTS.md).
