# EPS identification file formats (d), M7

All CSV, header row, SI units.

```
IN                     OUT (data/eps/)
step  ego ──┐      ┌─► eps-parameters.csv
sweep ego ──┼─► ───┼─► fit-report.csv
ramp  ego ──┘      └─► <name>-predicted.csv
```

## Input: cleaned `ego` log

| Column | Unit | Required |
| --- | --- | --- |
| `t` | s | Yes |
| `delta_sw` | rad | Yes |
| `delta_sw_dot` | rad/s | Yes |
| `T_sens` | Nm | Yes |
| `T_EPS` | Nm | Yes |
| `v` | m/s | Yes |
| `T_req` | Nm | No; used only if every log has it |

A missing column or empty cell stops the run with an error naming it.

## Output: `eps-parameters.csv`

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

Units: `J_c` kg·m², `B_c` Nm·s/rad, `k_tb` Nm/rad, `T_fric` Nm, `tau_d` s, `f_bw` Hz, `delta_rate` rad/s. A row is left out if no log could give it.

## Output: `fit-report.csv`

`parameter,value,std,residual_rms,note` — one row per value, then one fit-error row per log. `note` says which input torque was used and carries the no-`T_req` warning.

## Output: `<name>-predicted.csv`

`t,delta_sw_pred` — model angle, compared with the robot's steering angle in `gt`.

Example values are placeholders.
