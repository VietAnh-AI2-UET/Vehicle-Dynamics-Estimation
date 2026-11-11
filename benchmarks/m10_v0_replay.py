"""Dataset-specific OFFLINE M10 v0 adapter/replay; not the production M12.

Uses the handoff README_DATA.md/load_min.py conversion table and meta.json
update-row rule. Runtime boundary reads only ego, nominal parameters and a
restricted metadata contract. Scoring reads gt/truth separately afterward.
No estimator parameters are fitted or tuned against the handoff.
"""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass, replace
import hashlib
import json
from math import atan2, degrees, isfinite, isnan, pi
from pathlib import Path
import platform

from .m3_end_to_end import Score, synthetic_settings
from .m3_pipeline import EgoSample, PipelineRunner, ReferenceSample
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.state_estimator import NominalVehicleParameters


DEFAULT_HANDOFF = Path("data/vde_m10_v0_straight_circle/vde_sim")
RUNS = ("straight_s42", "circle_lin_s42", "circle_s42")
# Same conversions as Member A load_min.EGO_MAP; a_x/a_y map to the existing
# normalized adapter's ax/ay names. No division by steering ratio here: M3
# already maps SI handwheel radians to road-wheel angle exactly once.
CHANNELS = (
    ("Vehicle speed", "v", "km/h", 1/3.6),
    ("Front left wheel speed", "v_fl", "km/h", 1/3.6),
    ("Front right wheel speed", "v_fr", "km/h", 1/3.6),
    ("Rear left wheel speed", "v_rl", "km/h", 1/3.6),
    ("Rear right wheel speed", "v_rr", "km/h", 1/3.6),
    ("Standstill", "standstill", "flag", 1.),
    ("Longitudinal acceleration, raw", "ax", "m/s2", 1.),
    ("Lateral acceleration, raw", "ay", "m/s2", 1.),
    ("Yaw rate, raw", "r", "deg/s", pi/180),
    ("Steering wheel angle", "delta_sw", "deg", pi/180),
)


def csv_rows(path, required):
    with Path(path).open(newline="", encoding="utf-8-sig") as stream:
        reader = csv.DictReader(stream)
        if reader.fieldnames is None or set(reader.fieldnames) != set(required) or len(reader.fieldnames) != len(required):
            raise ValueError(f"unexpected v0 CSV schema: {path}")
        for row in reader:
            if None in row or any(v is None for v in row.values()):
                raise ValueError("malformed CSV row")
            yield row


@dataclass(frozen=True)
class Sampling:
    name: str
    column: str
    unit: str
    scale: float
    every: int


@dataclass(frozen=True)
class V0Contract:
    run_id: str
    dt: float
    rows: int
    t_last: float
    channels: tuple[Sampling, ...]


def read_contract(run_dir):
    """Select only clock/convention/sampling fields; discard config/fault truth."""
    meta = json.loads((Path(run_dir)/"meta.json").read_text(encoding="utf-8"))
    grid = meta["grid"]
    if (meta["generator"] != "m10-v0.1" or grid["dt_s"] != .01 or grid["t_first"] != 0.
            or type(grid["rows"]) is not int or grid["rows"] < 1
            or not isfinite(grid["t_last"]) or abs(grid["t_last"]-(grid["rows"]-1)*.01) > 1e-9):
        raise ValueError("only the documented M10 v0 zero-origin 100 Hz grid is supported")
    conventions = meta["conventions"]
    # Dataset-specific assertions, not an interpretation engine for arbitrary
    # frame, timestamp, speed or sensor semantics.
    expected = {
        "frame": "ISO 8855 body frame at CoG: x forward, y left, z up",
        "vehicle_speed": "mean of rear wheel speeds = longitudinal velocity vx at the rear axle (= vx at CoG), >= 0, NOT |v|",
        "steering_wheel_angle": "+ = left (CCW); road-wheel angle delta = SWA / steering_ratio",
        "sensor_location": "all inertial sensors at the CoG",
        "lateral_acceleration": "+ = to the left; specific force at CoG (flat road: no gravity term)",
    }
    if any(conventions.get(k) != v for k, v in expected.items()):
        raise ValueError("unsupported/undeclared v0 coordinates or signal semantics")
    sampling_text = ("Every ego signal is the sensor reading at exactly t of its update row (no latency). "
                     "Rows between updates repeat the last value (zero-order hold). "
                     "Noise is drawn once per real sample, so held rows are exact repeats.")
    if meta.get("sampling") != sampling_text:
        raise ValueError("documented no-latency/ZOH sampling contract required")
    channels = []
    for name, column, unit, scale in CHANNELS:
        source = meta["signals"][name]
        every = source["update_every_rows"]
        if (type(every) is not int or every not in (1, 2) or source["unit"] != unit
                or source["rate_hz"] != 100/every or source["first_update_t"] != 0.
                or source["latency_s"] != 0.
                or source["update_rows"] != f"round(t/0.01) % {every} == 0"):
            raise ValueError(f"unsupported v0 sampling metadata: {name}")
        channels.append(Sampling(name, column, unit, scale, every))
    return V0Contract(meta["run_id"], .01, grid["rows"], grid["t_last"], tuple(channels))


def read_nominal(run_dir):
    expected_units = dict(m="kg", Iz="kg*m^2", lf="m", lr="m",
                          Cf="N/rad (front axle, both tyres)", Cr="N/rad (rear axle, both tyres)",
                          steering_ratio="-")
    values = {}
    seen = set()
    for row in csv_rows(Path(run_dir)/"nominal_params.csv", ("parameter", "value", "unit", "source")):
        name = row["parameter"]
        if name in seen:
            raise ValueError("duplicate nominal parameter")
        seen.add(name)
        if name in expected_units:
            if row["unit"] != expected_units[name] or row["source"] != "simulator_nominal":
                raise ValueError(f"unsupported nominal unit/provenance: {name}")
            values[name] = float(row["value"])
    if set(values) != set(expected_units):
        raise ValueError("missing required declared nominal parameter")
    return NominalVehicleParameters(values["m"], values["Iz"], values["lf"], values["lr"],
                                    values["Cf"], values["Cr"], values["steering_ratio"])


@dataclass(frozen=True)
class V0Observation:
    ego: EgoSample
    fresh: tuple[tuple[str, bool], ...]


def normalized_observations(run_dir, contract, coordinate_contract):
    """Strict v0 finite-file-availability policy, NOT generic sensor validity.

    Freshness comes only from declared update rows, never changes in value or
    a reference file. Held source_t is the exact earlier CSV timestamp.
    """
    last = {}
    count = 0
    for k, row in enumerate(csv_rows(Path(run_dir)/"ego.csv", ("t",)+tuple(c.name for c in contract.channels))):
        t = float(row["t"])
        if not isfinite(t) or abs(t-k*contract.dt) > 1e-9 or k >= contract.rows:
            raise ValueError("v0 timestamp/grid discontinuity; no resampling performed")
        signals, fresh_flags = {}, []
        for channel in contract.channels:
            value = None if row[channel.name] == "" else float(row[channel.name])
            finite = value is not None and isfinite(value)
            if channel.column == "standstill" and finite and value not in (0., 1.):
                raise ValueError("standstill must be the supplied v0 0/1 flag")
            # Matches load_min's k = round(t/dt); timestamp check makes k
            # unambiguous and metadata every determines real update identity.
            fresh = k % channel.every == 0
            if fresh:
                last[channel.column] = (t, value)
            elif value != last[channel.column][1] and not (
                    value is not None and last[channel.column][1] is not None
                    and isnan(value) and isnan(last[channel.column][1])):
                raise ValueError(f"documented held sample changed: {channel.name}")
            converted = (bool(value) if channel.column == "standstill" else value*channel.scale) if finite else None
            signals[channel.column] = Signal(converted, finite, last[channel.column][0])
            fresh_flags.append((channel.column, fresh))
        fid = FrameId("m10-v0:"+contract.run_id, 0, k)
        raw = M2InputFrame(fid, t, coordinate_contract,
                           GateSample(t, signals["standstill"], signals["v"], signals["r"],
                                      tuple(signals[n] for n in ("v_fl", "v_fr", "v_rl", "v_rr"))),
                           signals["ax"], signals["ay"])
        yield V0Observation(EgoSample(raw, signals["delta_sw"], 0), tuple(fresh_flags))
        count += 1
    if count != contract.rows:
        raise ValueError("v0 row count differs from sampling metadata")


def settings_for_run(run_dir, *, start_mode="wait_for_seed"):
    # Preserve all previous numerical Q/R/P, bounds, gates and lease choices.
    # Only nominal vehicle values come from the required handoff CSV.
    return replace(synthetic_settings("straight"), nominal=read_nominal(run_dir), start_mode=start_mode)


def scoring_data(run_dir, contract):
    """Separate scoring boundary: no returned values reach PipelineRunner."""
    run_dir = Path(run_dir)
    truth = list(csv_rows(run_dir/"truth.csv", ("t", "vx_ref", "vy_ref", "beta_ref", "r_ref", "ax_ref", "ay_ref",
                                               "bank_ref", "grade_ref", "b_r_ref", "b_ax_ref", "b_ay_ref", "delta_ref")))
    with (run_dir/"gt.csv").open(newline="", encoding="utf-8-sig") as stream:
        gt = list(csv.DictReader(stream))
    if len(truth) != contract.rows or len(gt) != contract.rows:
        raise ValueError("reference length differs from ego grid")
    references = []
    errors = Counter()
    for k, (ref, instrument) in enumerate(zip(truth, gt)):
        t = float(ref["t"])
        if abs(t-k*contract.dt) > 1e-9 or float(instrument["t"]) != t:
            raise ValueError("references not on identical grid; no scoring alignment/interpolation")
        values = [float(ref[n]) for n in ("vy_ref", "beta_ref", "b_r_ref")]
        if not all(isfinite(v) for v in values):
            raise ValueError("nonfinite scoring reference")
        references.append(ReferenceSample(t, *values))
        vx, vy, yaw = (float(instrument[n]) for n in ("Ego forward velocity", "Ego lateral velocity", "Ego yaw rate"))
        if not all(isfinite(v) for v in (vx, vy, yaw, float(ref["vx_ref"]), float(ref["r_ref"]))):
            raise ValueError("nonfinite reference crosscheck")
        errors["vy_max_abs_mps"] = max(errors["vy_max_abs_mps"], abs(vy-values[0]))
        errors["vx_max_abs_mps"] = max(errors["vx_max_abs_mps"], abs(vx-float(ref["vx_ref"])))
        errors["beta_max_abs_rad"] = max(errors["beta_max_abs_rad"], abs((atan2(vy, vx) if vx >= 1. else 0.)-values[1]))
        errors["yaw_rate_max_abs_radps"] = max(errors["yaw_rate_max_abs_radps"], abs(
            yaw*pi/180-float(ref["r_ref"])))
    return references, dict(errors)


def replay(run_dir, *, start_mode="wait_for_seed", return_scoring_trace=False, settings_override=None):
    run_dir = Path(run_dir)
    contract = read_contract(run_dir)
    settings = settings_for_run(run_dir, start_mode=start_mode) if settings_override is None else settings_override
    if settings.nominal != read_nominal(run_dir):
        raise ValueError("offline profile must retain nominal_params.csv as its vehicle source")
    runner = PipelineRunner(settings)
    # Execute without opening gt.csv or truth.csv. Scoring occurs only AFTER
    # all issued outcomes are frozen. Retaining a trajectory is offline cost.
    outcomes, samples, retained = [], [], []
    fresh_counts, source_counts, source_last = Counter(), Counter(), {}
    reasons, init_reasons, gate_reasons, phases = Counter(), Counter(), Counter(), {}
    nis, nis_accepted, init_acceptance, envelope_events = [], [], None, []
    last_reason = None
    for observation in normalized_observations(run_dir, contract, settings.ekf.coordinate_contract):
        ego = observation.ego
        out = runner.step(ego)
        outcomes.append(out)
        samples.append(ego)
        retained.append(runner.retained_counts())
        fresh_counts.update(dict(observation.fresh))
        for name, signal in (("r", ego.raw.ego.r), ("v", ego.raw.ego.v), ("delta_sw", ego.steering_wheel_angle)):
            if signal.source_t != source_last.get(name):
                source_counts[name] += 1
                source_last[name] = signal.source_t
        initial = out.correction.initialization
        init_reasons[initial.reason.value] += 1
        gate_reasons[initial.gate.reason.value] += 1
        if initial.valid_yaw_bias and init_acceptance is None:
            init_acceptance = dict(t=ego.raw.t, bias_radps=initial.bias_r, bias_degps=degrees(initial.bias_r),
                                   diagnostics=vars(initial.diagnostics))
        if out.estimate is not None:
            reasons[out.estimate.reason] += 1
            if out.estimate.nis is not None:
                nis.append(out.estimate.nis)
                if out.estimate.yaw_update_used:
                    nis_accepted.append(out.estimate.nis)
            if (out.estimate.reason in ("state_outside_envelope", "posterior_outside_envelope")
                    and out.estimate.reason != last_reason):
                envelope_events.append(dict(t=ego.raw.t, reason=out.estimate.reason,
                                            state=out.estimate.state, nis=out.estimate.nis,
                                            ego_speed_mps=ego.raw.ego.v.value,
                                            handwheel_rad=ego.steering_wheel_angle.value))
            last_reason = out.estimate.reason
    references, crosscheck = scoring_data(run_dir, contract)
    if init_acceptance is not None:
        ref = references[round(init_acceptance["t"]/contract.dt)]
        init_acceptance["error_degps_scoring_only"] = degrees(init_acceptance["bias_radps"]-ref.yaw_bias_radps)
    score = Score(warmup_s=0.)
    meta = json.loads((run_dir/"meta.json").read_text(encoding="utf-8"))
    phase_specs = meta["phases"]  # Offline annotation only, after execution.
    for spec in phase_specs:
        phases[spec["name"]] = Score(warmup_s=0.)
    for ego, out, bounds, reference in zip(samples, outcomes, retained, references):
        score.observe(ego, out, reference, bounds)
        for i, spec in enumerate(phase_specs):
            if spec["t_start"] <= ego.raw.t < spec["t_end"] or (
                    i == len(phase_specs)-1 and ego.raw.t == spec["t_end"]):
                # Keep provenance across phase boundaries. A new phase is not
                # a new estimator session; active offsets can reference an
                # approval issued in the preceding phase.
                phases[spec["name"]]._approved_packets = score._approved_packets
                phases[spec["name"]].observe(ego, out, reference, bounds)
                break
    from .m3_robustness import distribution
    files = {}
    for filename in ("ego.csv", "nominal_params.csv", "gt.csv", "truth.csv", "meta.json"):
        digest = hashlib.sha256((run_dir/filename).read_bytes()).hexdigest()
        expected = meta.get("sha256", {}).get(filename)
        if expected is not None and digest != expected:
            raise ValueError(f"handoff hash mismatch: {filename}")
        files[filename] = dict(sha256=digest, matches_declared_hash=digest == expected if expected else None)
    result = dict(run_id=contract.run_id, start_mode=settings.start_mode, settings=settings.as_dict(),
                runtime_inputs="ego.csv + nominal_params.csv + selected v0 sampling/convention metadata only",
                validity_policy="finite well-formed v0 file sample availability; NOT production sensor health",
                freshness_policy="metadata update_every_rows modulo grid index, original fresh-row t, zero-order hold",
                fresh_counts=dict(fresh_counts), distinct_sources=dict(source_counts), initialization=init_acceptance,
                initializer_reasons=dict(init_reasons), gate_reasons=dict(gate_reasons), m3_reasons=dict(reasons),
                nis_all=distribution(nis), nis_accepted=distribution(nis_accepted), envelope_events=envelope_events,
                gt_truth_crosscheck=crosscheck, files=files,
                tyre_model_validation_annotation=meta["tyre_model"],
                overall=score.result(), phases={name: s.result() for name, s in phases.items()})
    if return_scoring_trace:
        # Scoring-only output, created after execution; never an input channel.
        return result, tuple((ref, out.estimate) for ref, out in zip(references, outcomes))
    return result


def common_circle_scores(linear, pacejka):
    """Compare identical valid times; independent survivor RMSEs are unequal masks."""
    if len(linear) != len(pacejka):
        raise ValueError("paired scoring traces must have equal length")
    errors = {name: {metric: [] for metric in ("vy_mps", "beta_deg", "bias_degps")}
              for name in ("linear", "pacejka")}
    for (ref_l, estimate_l), (ref_p, estimate_p) in zip(linear, pacejka):
        if ref_l.t != ref_p.t:
            raise ValueError("paired references must have identical timestamps")
        lateral = (estimate_l is not None and estimate_p is not None
                   and estimate_l.lateral_valid and estimate_p.lateral_valid)
        bias = (estimate_l is not None and estimate_p is not None
                and estimate_l.yaw_bias_valid and estimate_p.yaw_bias_valid)
        for name, ref, estimate in (("linear", ref_l, estimate_l), ("pacejka", ref_p, estimate_p)):
            if lateral:
                errors[name]["vy_mps"].append(estimate.vy_mps-ref.vy_mps)
                errors[name]["beta_deg"].append(degrees(estimate.sideslip_rad-ref.beta_rad))
            if bias:
                errors[name]["bias_degps"].append(degrees(estimate.total_yaw_bias_radps-ref.yaw_bias_radps))
    return {name: {metric: dict(n=len(values), rmse=(sum(v*v for v in values)/len(values))**.5 if values else None)
                   for metric, values in metrics.items()} for name, metrics in errors.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--handoff", type=Path, default=DEFAULT_HANDOFF)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--start-mode", choices=("wait_for_seed", "immediate"), default="wait_for_seed")
    args = parser.parse_args()
    if args.output.exists():
        parser.error("output exists; choose a fresh filename")
    for name in ("README_DATA.md", "load_min.py"):
        if not (args.handoff/name).is_file():
            parser.error(f"missing documented handoff: {name}")
    result = dict(handoff=str(args.handoff), python=platform.python_version(), platform=platform.platform(),
                  processor=platform.processor(), numerical_policy="unchanged milestone-1 synthetic baseline; "
                  "nominal values from nominal_params.csv only; no tuning against data",
                  timing="serialized full PipelineRunner.step; conversion/file parsing and scoring excluded; "
                  "no pacing, GC unchanged; desktop observations only",
                  source_sha256={name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in (
                      "benchmarks/m10_v0_replay.py", "benchmarks/m3_pipeline.py", "vde/bias_removal.py",
                      "vde/bias_feedback.py", "vde/state_estimator.py")},
                  documentation_sha256={name: hashlib.sha256((args.handoff/name).read_bytes()).hexdigest()
                                        for name in ("README_DATA.md", "load_min.py")}, runs=[])
    traces = {}
    for run in RUNS:
        summary, traces[run] = replay(args.handoff/"out"/run, start_mode=args.start_mode, return_scoring_trace=True)
        result["runs"].append(summary)
        print(run, flush=True)
    result["circle_common_valid_scoring_only"] = common_circle_scores(traces["circle_lin_s42"], traces["circle_s42"])
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(args.output)


if __name__ == "__main__":
    main()
