# `ui`

Static mock of the M11 UI. Open `ui/index.html` in a browser.

## Start reading

1. `ui/index.html`: the hidden `input.state` controls at the top hold the page state.
2. `ui/styles.css`: reads those controls to switch tabs, run states and notes.
3. `docs/VDE-PRD-ENG.md` section 4.5: the UI specification. This mock follows PRD 0.7: each test is an `ego` log plus an optional `gt` log, and column hints use the real signal names.

## Dependencies

None. It does not load any external resource.
