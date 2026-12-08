# Online common architecture

Only what both modules need lives here. Algorithm parts used by one module stay in that module: TLS and buckets are in `EPS/`.

Each tunable value is declared once, with its default, unit and meaning. TUNING.md is generated from those declarations, so the document and the code cannot drift apart.
