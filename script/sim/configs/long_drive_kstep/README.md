# Long drive with a grip step

Segments 25–35 of `../long_drive/`, with the same speeds, curves and noise seeds, but true tyre grip Cf and Cr ×0.85 (`Cf_scale`, `Cr_scale` in each disturbance file).

Run `../long_drive/ld01_…` to `ld24_…`, then `ldk25_…` to `ldk35_…` here. The true grip then steps from 1.0 to 0.85 at drive time 800 s, and the filter's k label steps with it. "Run simulator" builds that chain as one scenario, `data/sim/long_drive_kstep/`.
