# Long drive (1200 s)

A long, varied drive for online (a). Its plots show the filter settling over time instead of repeating.

- 35 short segments, run in file-name order (`ld01_…` to `ld35_…`). Each file holds one scenario. The simulator runs one scenario type per file, so the drive is a chain of segments, and the filter carries its learned values from one segment to the next.
- Mostly turning: circle, sine sweep, step steer and lane keeping. Straight driving is 65 s in total, in four short pieces. The first piece starts with 5 s at standstill, which gives the gyro offset.
- Speeds 40, 60 and 80 km/h, mixed between segments.
- New noise seeds (3001–3035). No road bank and no grade, so delta_off has no bank to soak up.
- Same car as the other scenarios (`vehicle-true.csv` is a copy).

Lane keeping uses gentle curves only: 160 m at 40 km/h, 250–300 m at 60 km/h, 300 m at 80 km/h. Tighter curves make the simulator's driver model lose control and spin the car.

`../long_drive_kstep/` holds the same segments 25–35 with tyre grip ×0.85. Use segments 1–24 from here, then those, and the grip steps down at drive time 800 s.

"Run simulator" in the app builds the long drive as one scenario, `data/sim/long_drive/`. The simulator runs one manoeuvre per config, so it simulates each segment on its own in a temporary folder, then joins them in file-name order into one set of logs, like a real car would record it: `long_drive-ego.csv`, `-gt.csv`, `-sim-truth.csv`, plus `vehicle-measured.csv` and `vehicle-reference.csv`. Time runs on across segments, and a `Segment` column names the segment of each row. A column only some segments have (lane keeping's `driver_grip_ref`) is empty in the others.

The app's long-drive box takes `long_drive-ego.csv` and restarts the filter's motion state at each change of `Segment`, because the car's motion jumps there (the segments are simulated apart). The learned values carry on.

By hand: `python -m script.sim <file>.yaml` for each file, then `script.sim.join.join` on the logs in file-name order.
