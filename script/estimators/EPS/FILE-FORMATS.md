# EPS identification file formats (d), M7

All csv, header row, SI units.

```
INPUT                          OUTPUT (data/eps/)
step  ego csv ──┐          ┌──► eps-parameters.csv
sweep ego csv ──┼─► (d) ───┼──► fit-report.csv
ramp  ego csv ──┘          └──► <name>-predicted.csv   one per log
```

## Input: cleaned ego log

One per manoeuvre (`step`, `sweep`, `ramp`). Already cleaned by M12: short names, SI, 100 Hz. Other columns are ignored.

| Column | Unit | Required |
|---|---|---|
| `t` | s | Yes |
| `delta_sw` | rad | Yes |
| `delta_sw_dot` | rad/s | Yes |
| `T_sens` | Nm | Yes |
| `T_EPS` | Nm | Yes |
| `v` | m/s | Yes |
| `T_req` | Nm | No. Used as input only when every log has it |

Missing required column, or an empty / NaN cell in one → run stops with an error naming it. The fit can't run through gaps.

## Output: `eps-parameters.csv`

The EPS model for (b)(e). Same shape as the override file (PRD §4.4).

```
parameter,value
J_c,0.04
B_c,0.3
k_tb,2.0
T_fric,1.5
tau_d,0.03
f_bw,4.0
delta_rate,8.7
```

| Parameter | Unit |
|---|---|
| `J_c` | kg·m² |
| `B_c` | Nm·s/rad |
| `k_tb` | Nm/rad |
| `T_fric` | Nm |
| `tau_d` | s |
| `f_bw` | Hz |
| `delta_rate` | rad/s |

A row is left out when no log could give it (e.g. `f_bw` without a sweep).

## Output: `fit-report.csv`

```
parameter,value,std,residual_rms,note
J_c,0.04,0.0001,,"column fit, input T_EPS"
tau_d,0.03,0.0001,,"column fit, input T_EPS: motor torque to angle only"
f_bw,1.4,,,"sine sweep, input T_EPS"
delta_rate,8.1,,,max |delta_sw_dot| over all logs
residual_sweep,,,0.013,delta_sw residual on sweep log
```

- One row per parameter, then one `residual_<log>` row per log (angle RMS, rad).
- `std`: column parameters only. Empty otherwise.
- `note`: input signal used; the no-`T_req` warning for `tau_d` (FR-U12).

## Output: `<name>-predicted.csv`

```
t,delta_sw_pred
0.00,0.0012
```

Model angle on that log's input. Scoring compares it with `gt_robot_angle` (sine sweep, AC-08).

Values in the examples are placeholders.
