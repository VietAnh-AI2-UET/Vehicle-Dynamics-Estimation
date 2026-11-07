# 4. Assume one wide CSV per log until a real log arrives

## Context

- The project has a list of signals but no real log, so the file layout is unknown (`docs/signal-mapping.md`, PRD R9).
- Development cannot wait: the simulator and UI need a format now (PRD R13).

## Decision

- Assume one wide CSV: a time column `t` in seconds and one column per signal, named as in `docs/motion-signal-list.csv`.
- Accept an optional `ego: ` or `gt: ` column prefix. Slower signals may be empty between samples.
- Keep this assumption inside M12 (`vde/log_loader.py`, PRD R9).
- The simulator writes the same format, so real and simulated logs share a path (PRD FR-S4, FR-S7).

TODO: confirm rationale for choosing a wide layout over alternatives such as one file per signal or rate. Neither the code nor the docs compare them.

## Consequences

- A different real layout should change only the reading step in `load_log`, along with the simulator's writer.
- Passing a DataFrame to `load_log` bypasses CSV parsing, and the tests use this.
- The layout is unconfirmed until real logs arrive. It remains an open question in the PRD.
