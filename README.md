# Vehicle-Dynamics-Estimation

Estimates vehicle quantities that no production sensor measures, such as sideslip `β`, road bank and grade, sensor biases, cornering-stiffness ratios and driver torque, for an L2/L2+ lateral control feature. The planned product is a simulator script plus a UI that loads its CSV files ([PRD](docs/VDE-PRD-ENG.md)).

## Requirements

A web browser for the UI mock and presentation. The scripts in `script/` need Python 3.10+ and the packages in `requirements.txt` (`numpy`, `pyyaml`, `scipy`, `dash`, `plotly`; `matplotlib` only for benchmark plots).

## Installation

```bash
pip install -r requirements.txt
```

## How to run

The Member B baseline runs from the command line. The UI runs locally:

| What | How |
| --- | --- |
| UI | `python -m script.app`, then open http://localhost:8050. All tabs are linked; (b) (c) (e) limits in `script/app/README.md` |
| UI mock | Open `ui/index.html` in a browser. It is HTML and CSS only, with no backend or real data |
| Presentation | Open `presentation/slideshow.html` in a browser |

The simulator supports straight and circle scenarios:

```bash
python -m script.sim script/sim/configs/circle.yaml
```

It writes its files to `data/sim/<scenario>/`. Upload those files in the UI,
or clean them first with `python -m script.log_loader --ego … --gt …`.
EPS identification and the
M12 log loader are implemented; their outputs still need the explicit
signal/timing contracts described below before online estimation.

## Member B integration API

The Dash UI links tabs (b), (c), (e) to this API through `script/app/online.py`.

`vde.online_pipeline.OnlinePipeline` combines M2/M3, M5/M6, nominal parameter
selection and the independent M9 driver-torque estimator. The runtime imports
no benchmark, simulator or file reader. Call it once per declared 10 ms frame:

```python
from vde.online_pipeline import OnlineConfig, OnlinePipeline
from vde.online_contract import frame_from_dict

pipeline = OnlinePipeline(OnlineConfig.from_dict(config_dict))
result = pipeline.step(frame_from_dict(input_packet))
ui_packet = result.as_dict()
```

Use one instance per serial stream. `VDE_MEMBER_B_INPUT_V1` packets declare
session/sensor/M3 epochs, cycle ID, processing time, clock, coordinate contract,
SI units and per-channel `{value, valid, source_t}`. Steering is handwheel
radians; velocity is body-longitudinal at CoG. Missing values remain null.
Preserve original sample times during holds. Producers must supply only
information available by processing time. Session/epoch changes reset the
appropriate estimator history. Protocol exceptions require an explicit
`pipeline.reset()` or a new instance; ordinary missing channels return statuses.

`VDE_MEMBER_B_OUTPUT_V1` contains separate state, gate, adaptation, parameter
selection and driver statuses, plus prerequisite reasons. Bank, grade and
accelerometer-bias estimates remain null. Missing torque produces unknown
hands-on while state processing continues. M9 can run while M3 initializes.
Override remains unknown pending a defined policy.

Optional `corrected_ay` requires explicit opt-in, current-frame identity,
coordinate and evidence declarations and a value bound to the raw measurement
minus its declared offset. `vde.lateral_correction.declare_lateral_correction`
can apply approved bias and gravity offsets; it does not estimate either.
Neither missing offset defaults to zero. Without FR-C4-compatible correction,
M5 stays closed and M6 freezes; qualified prior parameters are held.

Optional torque packets contain only `T_sens`, `T_EPS`, `T_aligning`, with
per-component validity, original source time, availability time, mapping ID,
clock and unit/sign/reference declarations. The supported estimator convention
is N·m (`Nm` in the schema), positive handwheel-left, at the handwheel/column,
with `T_sens = T_driver + T_EPS + T_aligning`. Incoming motor torque requires
a verified conversion first. Set `driver_actor` to `human` or
`simulated_driver` only when known; `unknown` and `robot` remain unqualified.
The Signal List's steering torque 100 Hz, motor torque 50 Hz and driver torque
50 Hz are provisional M9 mappings; driver torque is scoring-only, never an
estimator input. Torque signs/reference points and aligning-torque provenance
are still required from the producer. The current M10 export has no usable
torque/hands-on evidence.

Generate a complete reproducible packet/config example, then replay it:

```bash
python -m benchmarks.member_b_pipeline demo --output data/member-b-composed
python -m benchmarks.member_b_pipeline replay --input data/member-b-composed/frames.jsonl --config data/member-b-composed/config.json --output data/member-b-composed-replay
```

The demo preserves the existing state fixture's 538 M6 updates in 1,501
frames. Its separately labelled torque sequence is an arithmetic fixture,
with experimental 0.50 N·m entry and 0.25 N·m exit thresholds; it is not
integrated M10/AC-09 evidence. It also writes a missing-optional-input trace,
where M9 stays unknown and M6 has zero updates. Configuration includes every
state/gate/RLS/M9 setting and can be changed without editing the estimator.

To use the reviewed raw Member A simulator export, first generate the legacy
demo below, then run:

```bash
python -m benchmarks.member_b_pipeline member-a --ego data/member-b-baseline/member-a-inputs/straight-ego.csv --measured data/member-b-baseline/member-a-inputs/vehicle-measured.csv --nominal data/member-b-baseline/member-a-inputs/nominal-set.csv --manifest data/member-b-baseline/member-a-inputs/manifest.json --settings data/member-b-baseline/member-a-inputs/settings.json --output data/member-a-composed
```

This path preserves the raw simulator adapter's contract and does not
fabricate torque or FR-C4 correction. M12's general linear interpolation
output needs original source/availability timestamps and validity before it
can be adapted to the online API. A complete nominal set or explicit override
is required; circle-only identification is insufficient.

Offline driver scoring is a separate command:

```bash
python -m benchmarks.member_b_pipeline score --outputs data/member-b-composed/outputs.jsonl --references data/member-b-composed/fixture-references.jsonl --manifest data/member-b-composed/fixture-reference-manifest.json --output data/member-b-fixture-score
```

Scoring requires a declared common clock/session, 10 ms coverage, independent
ON/OFF events on that grid and independent torque/state references. It reports
event delay, time-weighted false-on rate, unknown coverage, missed/censored
events and torque RMSE. The experimental checks use delay ≤200 ms and false-on
<1%; unknown classifications cannot qualify a nominal acceptance run. Output
`t` must represent actual logical availability for this replay metric; wall
clock/ECU latency is not measured. Arithmetic fixtures or missing independent
references always remain `not_evaluable`. Changing a manifest label alone
does not establish independence: producer provenance requires review.

## Member B baseline

For the tested Python 3.10 baseline and test environment:

```bash
python -m pip install -r requirements-baseline.txt
```

From the repository root, run:

```bash
python -m benchmarks.member_b_baseline demo --output data/member-b-baseline
```

Choose a new output directory for each run. Existing directories are never
overwritten. The command generates data, runs the existing M2/M3 → M5/M6
baseline, checks deliberate failures, and writes:

| Output | Contents |
| --- | --- |
| `summary.json` | Configuration, counts, checks, parameter sources and pending work |
| `integrated.csv` | Flat-road simulation with declared accelerometer calibration; actual M6 updates and exact freeze on skips |
| `forced-failure.csv` | A one-tick numerical exception in the real M3 prediction at 11 s, after adaptation; M3 latches failure and selected parameters revert to nominal |
| `missing-steering.csv` | Missing steering at 11 s; invalid state output and nominal selection until the existing estimator requalifies |
| `member-a-replay.csv` | Replay of an eight-second Member A simulator export through the MB-1 adapter |
| `m9-synthetic.json` | Separate declared synthetic torque examples: 0.60 N·m hands-on, hands-off, opposite direction and invalid inputs |
| `member-a-inputs/` | Reusable ego/parameter inputs, manifest and settings; simulator scoring sidecars remain separate |

The same command in another fresh directory produces byte-identical files.
Replay just the generated Member A example with:

```bash
python -m benchmarks.member_b_baseline replay --ego data/member-b-baseline/member-a-inputs/straight-ego.csv --measured data/member-b-baseline/member-a-inputs/vehicle-measured.csv --nominal data/member-b-baseline/member-a-inputs/nominal-set.csv --manifest data/member-b-baseline/member-a-inputs/manifest.json --settings data/member-b-baseline/member-a-inputs/settings.json --output data/member-b-replay
```

Replay reads ego, measured parameters, a complete nominal set/declared
override, manifest and settings. It does not read GT, simulator truth,
vehicle-reference or the true-vehicle file. The example's nominal override
comes from existing experimental settings; it is not an identification
accuracy result. Circle-only nominal output lacks some required parameters
and fails import explicitly. General real-vehicle logs require another
validated input contract; the adapter does not implement M12 resampling.

Each CSV row records validity, gate reason, adaptive ratios and selected
ratios. Invalid state values are empty, never filled with zero. `parameter_source`
distinguishes these cases:

| Source | Meaning |
| --- | --- |
| `nominal_fallback` | Current M3 state is unqualified/invalid, or a parameter/protocol failure occurred; selected ratios are nominal and `state_valid=false` |
| `nominal_initial` | M3 is qualified, with no accepted parameter update yet |
| `adapted_updated` | Current M6 update is accepted under the gate |
| `adapted_held` | M3 remains qualified and previously accepted parameters are held; ordinary gate closure does not select fallback |

Selection does not reset RLS theta/covariance or feed parameters into M3.
Qualified predict-only M3 can retain parameters while its existing validity
flags remain true. Numerical failure requires an explicit estimator reset;
the demo does not add autonomous recovery. Missing/unqualified information
and numerical failure have distinct diagnostic reasons. This is parameter
selection for a prototype, not a controller safety qualification.

The integrated fixture has an explicit flat-bank/known-accelerometer-bias
calibration. Raw Member A replay has no FR-C4 correction: M5 stays closed and
M6 freezes. This is an expected prerequisite result. Bank, grade and
accelerometer-bias estimation, convergence/accuracy acceptance and target-ECU
timing remain open. M9 remains synthetic with experimental thresholds and
unknown override; simulator torque/hands-on integration is pending.

Successful commands exit 0 and write `summary.json` with `status=completed`.
Invalid replay inputs exit 2, report the error, and write `error.json` rather
than a success summary. A failed run can contain an incomplete trace; use
the status file/exit code to decide whether it completed.

## How to run tests

```bash
python -m pip install -r requirements-baseline.txt
python -m pytest -q -p no:cacheprovider -rs
```

The focused baseline checks are:

```bash
python -m pytest -q -p no:cacheprovider -rs tests/test_parameter_selection.py tests/test_member_b_baseline.py tests/test_member_a_adapter.py tests/test_driver_torque.py
```

Historical or external-data tests may skip when their inputs are unavailable;
report skips separately from passing checks.

## Documentation

| Document | Content |
| --- | --- |
| [ARCHITECTURE.md](ARCHITECTURE.md) | Module map, planned flow, vocabulary |
| [CONTRIBUTING.md](CONTRIBUTING.md) | Conventions and how to open a PR |
| [docs/VDE-PRD-ENG.md](docs/VDE-PRD-ENG.md) | Requirements, metrics, risks, open questions |
| [docs/signal-mapping.md](docs/signal-mapping.md) | Parameter meanings, signal names, units, resampling, reference tiers |
| [docs/roadmap.md](docs/roadmap.md) | 4-week plan and module ownership |
| [script/sim/FILE-FORMATS.md](script/sim/FILE-FORMATS.md) | Layout of every simulator input and output file |
| [script/sim/README.md](script/sim/README.md) | How to run the simulator and make a new scenario |
| [script/sim/ARCHITECTURE.md](script/sim/ARCHITECTURE.md) | Simulator layout and data flow |
| [script/sim/FUNCTIONS.md](script/sim/FUNCTIONS.md) | Every simulator class and function, by file |
| [script/estimators/nominal/README.md](script/estimators/nominal/README.md) | How to run nominal identification (a) |
| [script/estimators/nominal/ARCHITECTURE.md](script/estimators/nominal/ARCHITECTURE.md) | Nominal identification layout and data flow |
| [script/estimators/nominal/FUNCTIONS.md](script/estimators/nominal/FUNCTIONS.md) | Every nominal identification class and function, by file |
| [script/estimators/EPS/README.md](script/estimators/EPS/README.md) | How to run EPS identification (d) |
| [script/estimators/EPS/ARCHITECTURE.md](script/estimators/EPS/ARCHITECTURE.md) | EPS identification layout, data flow, model |
| [script/estimators/EPS/FUNCTIONS.md](script/estimators/EPS/FUNCTIONS.md) | Every EPS identification class and function, by file |
| [script/estimators/EPS/FILE-FORMATS.md](script/estimators/EPS/FILE-FORMATS.md) | EPS identification input and output files |
| [script/log_loader/README.md](script/log_loader/README.md) | How to run the log loader (M12) |
| [script/log_loader/ARCHITECTURE.md](script/log_loader/ARCHITECTURE.md) | Log loader layout and data flow |
| [script/log_loader/FUNCTIONS.md](script/log_loader/FUNCTIONS.md) | Every log loader function, by file |
| [script/log_loader/FILE-FORMATS.md](script/log_loader/FILE-FORMATS.md) | Raw input and cleaned output files |
| [script/app/README.md](script/app/README.md) | How to run the UI (M11) |
| [script/app/ARCHITECTURE.md](script/app/ARCHITECTURE.md) | UI layout and data flow |
| [script/app/FUNCTIONS.md](script/app/FUNCTIONS.md) | Every UI function, by file |
| [script/app/FILE-FORMATS.md](script/app/FILE-FORMATS.md) | What each upload is and where it goes |
