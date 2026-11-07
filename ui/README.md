# `ui`

Static mock of the M11 UI. Open `ui/index.html` in a browser; there is nothing to install or build.

## Responsible for

- Showing the agreed screens: tabs (a)–(e), the sidebars and the Run flows.
- Showing button behaviour through CSS state only.

## Not responsible for

- Loading files, running estimators or showing real results. It has no JavaScript and no backend.
- Being the production UI. `docs/roadmap.md` section 7 calls it a static reference for the real one.

TODO: confirm the UI framework. The PRD says Dash, and `docs/roadmap.md` lists the decision as due by 11 Nov 2026.

## Start reading

1. `ui/index.html`: the hidden `input.state` controls at the top hold the page state.
2. `ui/styles.css`: reads those controls to switch tabs, run states and notes.
3. `docs/VDE-PRD-ENG.md` section 4.5: the UI specification. This mock predates PRD 0.6 and the real signal list, so its column hints use earlier names.

## Dependencies

None. It does not load any external resource.
