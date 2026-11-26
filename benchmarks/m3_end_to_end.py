"""Offline M2/M3 integration audit, replay, scoring and synthetic fault fixtures.

python -m benchmarks.m3_end_to_end --help
Runtime code is reused without modification. Member A's incomplete exports
are audited, never repaired with truth. Synthetic results are labeled apart.
"""

import argparse
from collections import Counter
import csv
from dataclasses import dataclass, replace
import hashlib
import json
from math import atan2, degrees, radians, sin, sqrt
from pathlib import Path
import platform
import tracemalloc

import numpy as np

from .m2_robustness import configurations
from .m3_validation import experiment_settings, plant_step
from .m3_pipeline import (
    EGO_COLUMNS, REFERENCE_COLUMNS, SIGNAL_UNITS, EgoSample, PipelineRunner, PipelineSettings,
    ReferenceSample, read_normalized_ego, read_references,
)
from vde.bias_feedback import FeedbackAction, FeedbackReason, FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.state_estimator import ModelAssumptions


CASES = ("straight", "constant_turn", "step_steer", "sine_steer", "low_speed",
         "moving_startup", "dropout_stale", "bias_drift", "parameter_mismatch",
         "source50", "feedback_outage", "global_reset", "m3_reset", "missing_standstill", "high_noise")


def synthetic_settings(case):
    nominal, ekf, policy, life = experiment_settings()
    if case == "feedback_outage":
        life = replace(life, initial_max_age_s=3.)  # Explicit policy-transition experiment.
    immediate = case in ("low_speed", "moving_startup", "m3_reset", "high_noise")
    return PipelineSettings(nominal, ekf, ModelAssumptions(True, True, True, True, True),
                            configurations()["base21"], policy, life,
                            "immediate" if immediate else "wait_for_seed")


@dataclass(frozen=True)
class SyntheticItem:
    ego: EgoSample
    reference: ReferenceSample
    deliver_feedback: bool


def synthetic_stream(case, *, samples=800, seed=71):
    """Extend milestone-1 independent ego/plant fixtures, not Member A logs.

    Speed, standstill and wheel values are explicitly prescribed fixture
    inputs. No such channel is inferred for the incomplete simulator CSVs.
    Truth is returned separately and is never a PipelineRunner argument.
    """
    if case not in CASES:
        raise ValueError("unknown synthetic scenario")
    settings = synthetic_settings(case)
    rng = np.random.default_rng(seed)
    x = np.zeros(2)
    last_delta = 0.
    held_r = held_source = None
    for i in range(samples):
        cycle = i % 400 if case == "global_reset" else i
        session = f"synthetic-{i//400}" if case == "global_reset" else "synthetic"
        t = round(cycle*.01, 8)
        if cycle == 0:
            x, last_delta = np.zeros(2), 0.
        elif t > 0:
            p = settings.nominal
            if case == "parameter_mismatch" and t >= 2.:
                p = replace(p, cf_n_per_rad=.8*p.cf_n_per_rad)
            # Existing independent 1 ms midpoint plant, fixed 15 m/s. During
            # stop/low-speed fixtures steering and true lateral states are zero.
            x = plant_step(x, last_delta, p)
        stopped = t < (.8 if case == "source50" else .4) and settings.start_mode == "wait_for_seed"
        speed = 0. if stopped else (1. if case == "low_speed" and t < 1. else 15.)
        delta = 0.
        if not stopped:
            if case in ("constant_turn", "parameter_mismatch"):
                delta = .015
            elif case == "step_steer":
                delta = .02 if t >= 1. else 0.
            elif case in ("sine_steer", "source50"):
                delta = .018*sin(1.4*max(0., t-1.))
        last_delta = delta
        bias = radians(.3 + (.02*max(0., t-2.) if case == "bias_drift" else 0.))
        divisor = 2 if case == "source50" else 1
        stale = case == "dropout_stale" and 3. <= t < 3.2
        if cycle % divisor == 0 and not stale:
            held_source = t
            # High-noise negative control uses Member A's declared gyro SD;
            # retain baseline EKF R/thresholds to expose noise-model mismatch.
            held_r = float(x[1]+bias+rng.normal(0., .002 if case == "high_noise" else 1e-4))
        yaw_valid = not (case == "dropout_stale" and 2. <= t < 2.2)
        yaw = Signal(held_r, yaw_valid, held_source)
        control_source = round((cycle//2)*.02, 8) if case == "source50" else t
        v = Signal(speed, True, control_source)
        standstill = (Signal(None, False, None) if case == "missing_standstill"
                      else Signal(stopped, True, control_source))
        # Acceleration values remain fixture measurements with unresolved bias.
        ay = Signal(speed*float(x[1]), True, t)
        ax = Signal(0., True, t)
        raw = M2InputFrame(FrameId(session, 0, cycle), t, settings.ekf.coordinate_contract,
                           GateSample(t, standstill, v, yaw, (v,)*4), ax, ay)
        steering = (Signal(None, False, None) if case == "dropout_stale" and 2.4 <= t < 2.6
                    else Signal(delta*settings.nominal.steering_ratio, True, t))
        m3_epoch = 1 if case == "m3_reset" and t >= 3. else 0
        ref = ReferenceSample(t, float(x[0]), atan2(float(x[0]), speed), bias)
        delivery = not (case == "feedback_outage" and 1. <= t < 3.8)
        yield SyntheticItem(EgoSample(raw, steering, m3_epoch), ref, delivery)


class Score:
    """Offline observer only. References never enter PipelineRunner.step()."""

    def __init__(self, *, warmup_s=2.):
        self.warmup_s = warmup_s
        self.counts = Counter()
        self.health, self.modes, self.feedback, self.expiry = (Counter() for _ in range(4))
        self.latencies, self.initialization, self.convergence, self.recoveries = [], [], [], []
        self.errors = {name: [] for name in ("vy_mps", "beta_deg", "bias_degps")}
        self.retained_max = Counter()
        self._seen_init = self._seen_convergence = False
        self._was_valid = False
        self._approved_packets = {}

    def observe(self, sample, outcome, reference, retained):
        frame, result = outcome.correction, outcome.estimate
        self.counts["samples"] += 1
        self.latencies.append(outcome.elapsed_ms)
        self.counts["observed_10ms_overruns"] += outcome.elapsed_ms > 10.
        if outcome.reset == "global":
            self._seen_init = self._seen_convergence = False
            self._was_valid = False
            self._approved_packets.clear()
        self.counts["seed_consumptions"] += outcome.seed_consumed
        if outcome.reset:
            self.counts[outcome.reset+"_starts"] += 1
        if frame.initialization.valid_yaw_bias and not self._seen_init:
            self.initialization.append(dict(session=frame.frame_id.session_id, t=frame.t))
            self._seen_init = True
        for axis in ("r", "ax", "ay"):
            correction = getattr(frame, axis)
            self.counts[axis+"_measurement_valid"] += correction.sample_valid
            self.counts[axis+"_bias_approved"] += correction.estimate_approved
            self.modes[axis+":"+correction.mode.value] += 1
            if correction.expiry_reason:
                self.expiry[axis+":"+correction.expiry_reason.value] += 1
            if correction.sample_valid:
                self.counts["correction_equation_violations"] += (
                    correction.corrected_value != correction.raw.value-correction.applied_offset)
            else:
                self.counts["invalid_raw_manufactured_values"] += correction.corrected_value is not None
        yaw = frame.r
        if yaw.source_packet is not None and yaw.estimate_approved:
            approved = self._approved_packets.get(yaw.source_packet)
            # An invalid measurement has no numerical applied offset, while
            # authority/selected bias can remain approved. Check its provenance
            # against selected metadata; do not invent a correction application.
            offset = yaw.applied_offset if yaw.sample_valid else yaw.selected.value
            self.counts["feedback_causality_violations"] += (
                approved is None or approved[0] >= frame.frame_id.cycle_id or approved[1] != offset)
        valid = result is not None and result.lateral_valid
        bias_valid = result is not None and result.yaw_bias_valid
        self.counts["lateral_valid"] += valid
        self.counts["yaw_bias_valid"] += bias_valid
        if valid and not self._seen_convergence:
            self.convergence.append(dict(session=frame.frame_id.session_id, t=frame.t))
            self._seen_convergence = True
        if valid and not self._was_valid:
            self.recoveries.append(dict(session=frame.frame_id.session_id, m3_epoch=sample.m3_epoch, t=frame.t))
        self._was_valid = valid
        self.health[result.health.value if result else "awaiting_seed"] += 1
        if result:
            self.counts["yaw_measurement_updates"] += result.yaw_update_used
            self.counts["numerical_failures"] += result.health.value == "numerical_failure"
            if result.information_t is not None:
                self.counts["future_information_violations"] += result.information_t > frame.t
            self.counts["invalid_accelerometer_bias_publications"] += (
                result.ax_bias_valid or result.ay_bias_valid
                or result.feedback.ax.action is FeedbackAction.ESTIMATE
                or result.feedback.ay.action is FeedbackAction.ESTIMATE)
            decision = outcome.decision
            if decision is None:
                self.counts["feedback_packets_withheld"] += 1
            else:
                self.counts["feedback_headers_approved"] += decision.header_accepted
                self.counts["feedback_headers_rejected"] += not decision.header_accepted
                for axis in ("r", "ax", "ay"):
                    status = getattr(decision, axis)
                    self.feedback[axis+":"+status.value] += 1
                    proposal = getattr(result.feedback, axis)
                    if proposal.action is FeedbackAction.ESTIMATE:
                        self.counts[axis+"_estimates_approved"] += status is FeedbackReason.STAGED
                        self.counts[axis+"_estimates_rejected"] += status is not FeedbackReason.STAGED
                        if axis == "r" and status is FeedbackReason.STAGED:
                            key = (result.feedback.m3_epoch, result.feedback.sequence)
                            self._approved_packets[key] = (frame.frame_id.cycle_id, proposal.estimate.value)
        if reference is not None and reference.t != frame.t:
            raise ValueError("reference identity/time mismatch; no scoring interpolation")
        self.counts["reference_missing"] += reference is None
        if frame.t >= self.warmup_s:
            self.counts["post_warmup_samples"] += 1
            self.counts["post_warmup_lateral_invalid"] += not valid
            self.counts["post_warmup_bias_invalid"] += not bias_valid
            if reference is not None and result is not None:
                if valid and reference.vy_mps is not None:
                    self.errors["vy_mps"].append(result.vy_mps-reference.vy_mps)
                if valid and reference.beta_rad is not None:
                    self.errors["beta_deg"].append(degrees(result.sideslip_rad-reference.beta_rad))
                if bias_valid and reference.yaw_bias_radps is not None:
                    self.errors["bias_degps"].append(degrees(result.total_yaw_bias_radps-reference.yaw_bias_radps))
        for name, count in retained.items():
            self.retained_max[name] = max(self.retained_max[name], count)

    def result(self):
        if not self.latencies:
            raise ValueError("no ego samples available for validation")
        counts = dict(self.counts)
        counts["lateral_invalid"] = counts["samples"]-counts.get("lateral_valid", 0)
        counts["yaw_bias_invalid"] = counts["samples"]-counts.get("yaw_bias_valid", 0)
        metrics = {}
        for name, errors in self.errors.items():
            metrics[name] = dict(scored_samples=len(errors), rmse=sqrt(sum(e*e for e in errors)/len(errors)) if errors else None,
                                 mean_error=sum(errors)/len(errors) if errors else None,
                                 max_abs_error=max(map(abs, errors)) if errors else None)
        return dict(counts=counts, accuracy=metrics, health=dict(self.health), correction_modes=dict(self.modes),
                    feedback=dict(self.feedback), expiry=dict(self.expiry), initialization=self.initialization,
                    first_convergence=self.convergence, valid_recoveries=self.recoveries,
                    latency_ms=dict(zip(("p50", "p95", "p99", "max"),
                                        map(float, np.percentile(self.latencies, [50, 95, 99, 100])))),
                    retained_max=dict(self.retained_max))


def run_synthetic(case, *, samples=800, seed=71):
    runner = PipelineRunner(synthetic_settings(case))
    score = Score()
    for item in synthetic_stream(case, samples=samples, seed=seed):
        outcome = runner.step(item.ego, deliver_feedback=item.deliver_feedback)
        score.observe(item.ego, outcome, item.reference, runner.retained_counts())
    return dict(name=case, origin="independent_synthetic_fixture", seed=seed,
                model_match=case != "parameter_mismatch", noise_model_match=case != "high_noise",
                settings=runner.settings.as_dict(), **score.result())


def audit_simulator(directory):
    """Read-only artifact inventory; never returns estimator inputs."""
    artifacts = []
    for path in sorted(Path(directory).glob("*.csv")):
        with path.open(newline="", encoding="utf-8-sig") as stream:
            reader = csv.DictReader(stream)
            columns = reader.fieldnames or []
            segments, gaps = Counter(), Counter()
            previous = {}
            count = 0
            for row in reader:
                count += 1
                if "time_s" in row and "segment_id" in row:
                    segment, t = row["segment_id"], float(row["time_s"])
                    segments[segment] += 1
                    if segment in previous:
                        gaps[str(round(t-previous[segment], 9))] += 1
                    previous[segment] = t
        artifacts.append(dict(path=str(path), sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                              rows=count, columns=columns, segments=dict(segments), time_step_counts=dict(gaps),
                              replay_status="NOT_TESTED",
                              blockers=["no production vehicle-speed channel", "no standstill channel",
                                        "road-wheel steering, not handwheel; no steering ratio",
                                        "no signal-validity/source-freshness metadata"]
                              if "time_s" in columns else ["summary/events/catalog, not ego time series"]))
    return dict(directory=str(directory), directory_exists=Path(directory).is_dir(), artifacts=artifacts,
                note="For the audited Member A exports, measured-channel provenance is documented in "
                     "virtual-sensors.js and companion metadata; other schemas need a separate provenance review. "
                     "No truth velocity, model_valid, nominal vx or wheel-derived proxy supplied as runtime evidence.")


def memory_probe(samples, seed):
    # Separate from latency: trace runner calls, excluding fixture/scorer allocation.
    runner = PipelineRunner(synthetic_settings("sine_steer"))
    traced_peak = 0
    checkpoints = []
    for i, item in enumerate(synthetic_stream("sine_steer", samples=samples, seed=seed)):
        tracemalloc.start()
        tracemalloc.reset_peak()
        runner.step(item.ego)
        current, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        traced_peak = max(traced_peak, peak)
        if i in (99, samples//2, samples-1):
            checkpoints.append(dict(cycle=i, incremental_traced_current_bytes=current,
                                    retained=runner.retained_counts()))
    return dict(max_incremental_traced_peak_bytes=traced_peak, checkpoints=checkpoints,
                note="Per-call newly traced allocations, not total heap or an ECU allocation guarantee")


def export_synthetic_fixture(directory, *, samples, seed):
    """Export an explicit independent fixture demonstrating the M12 contract.

    Writes already-SI samples only; no import/conversion of simulator data.
    Reference file is physically separate from ego and never passed to M2/M3.
    """
    directory = Path(directory)
    directory.mkdir()  # Fail if it already exists; preserve earlier research.
    settings = synthetic_settings("straight")
    manifest = dict(schema="VDE_NORMALIZED_EGO_V1", coordinate_contract=settings.ekf.coordinate_contract,
                    processing_period_s=.01, axes="COG_X_FORWARD_Y_LEFT_YAW_CCW",
                    speed_semantics="BODY_LONGITUDINAL_AT_COG", steering_semantics="HANDWHEEL",
                    origin="independent_synthetic_fixture", units=SIGNAL_UNITS,
                    provenance={name: dict(role="production_ego", column="synthetic_fixture_"+name)
                                for name in SIGNAL_UNITS})
    for name, data in (("manifest.json", manifest), ("settings.json", settings.as_dict())):
        (directory/name).write_text(json.dumps(data, indent=2), encoding="utf-8")
    with (directory/"ego.csv").open("x", newline="", encoding="utf-8") as ego_stream, \
            (directory/"reference.csv").open("x", newline="", encoding="utf-8") as ref_stream:
        ego_writer = csv.DictWriter(ego_stream, fieldnames=EGO_COLUMNS)
        ref_writer = csv.DictWriter(ref_stream, fieldnames=REFERENCE_COLUMNS)
        ego_writer.writeheader()
        ref_writer.writeheader()
        for item in synthetic_stream("straight", samples=samples, seed=seed):
            sample, ref = item.ego, item.reference
            raw = sample.raw
            row = dict(session_id=raw.frame_id.session_id, sensor_epoch=raw.frame_id.sensor_epoch,
                       m3_epoch=sample.m3_epoch, cycle_id=raw.frame_id.cycle_id, t=raw.t)
            ref_writer.writerow(dict(row, vy_mps=ref.vy_mps, beta_rad=ref.beta_rad, yaw_bias_radps=ref.yaw_bias_radps))
            signals = dict(standstill=raw.ego.standstill, v=raw.ego.v, r=raw.ego.r,
                           ax=raw.ax, ay=raw.ay, delta_sw=sample.steering_wheel_angle,
                           **dict(zip(("v_fl", "v_fr", "v_rl", "v_rr"), raw.ego.wheels)))
            for name, signal in signals.items():
                row[name] = str(signal.value).lower() if isinstance(signal.value, bool) else signal.value
                row[name+"_valid"] = str(signal.valid).lower()
                row[name+"_source_t"] = signal.source_t
            ego_writer.writerow(row)


def rescore_capture(path):
    """Recompute deterministic metrics, preserving the original timing capture.

    Only this milestone's confirmed invalid-raw causality instrumentation
    correction may change. Fail rather than silently accepting other drift.
    """
    data = json.loads(Path(path).read_text(encoding="utf-8"))
    for name in ("vde/bias_removal.py", "vde/bias_feedback.py", "vde/state_estimator.py"):
        if hashlib.sha256(Path(name).read_bytes()).hexdigest() != data["source_sha256"][name]:
            raise ValueError("runtime changed since capture; rescore forbidden")
    for old in data["synthetic_cases"]:
        fresh = run_synthetic(old["name"], samples=old["counts"]["samples"], seed=old["seed"])
        # JSON canonicalization normalizes tuple/list representation of configs.
        fresh = json.loads(json.dumps(fresh))
        fresh["latency_ms"] = old["latency_ms"]
        fresh["counts"]["observed_10ms_overruns"] = old["counts"]["observed_10ms_overruns"]
        corrected_count = fresh["counts"].get("feedback_causality_violations", 0)
        if "feedback_causality_violations" in old["counts"]:
            fresh["counts"]["feedback_causality_violations"] = old["counts"]["feedback_causality_violations"]
        if fresh != old:
            raise ValueError("unexpected deterministic metric/configuration change during rescore")
        if "feedback_causality_violations" in old["counts"]:
            old["counts"]["feedback_causality_violations"] = corrected_count
    data["rescore"] = dict(source=str(path), capture_sha256=hashlib.sha256(Path(path).read_bytes()).hexdigest(),
                           scorer_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                           reason="Invalid raw has selected approval metadata but no applied correction. "
                                  "Provenance now checked against selected bias in that case only. "
                                  "Original latency, overrun, memory and all other deterministic results preserved.")
    return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--simulator-examples", type=Path, default=Path("../vehicle-dynamics-visualizer/examples"))
    parser.add_argument("--samples", type=int, default=800)
    parser.add_argument("--seed", type=int, default=71)
    parser.add_argument("--ego", type=Path)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--settings", type=Path)
    parser.add_argument("--reference", type=Path)
    parser.add_argument("--export-fixture-dir", type=Path)
    parser.add_argument("--rescore-from", type=Path)
    args = parser.parse_args()
    if args.rescore_from:
        if any((args.ego, args.manifest, args.settings, args.reference, args.export_fixture_dir)):
            parser.error("rescore is separate from replay/export")
        rescored = rescore_capture(args.rescore_from)
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(rescored, stream, indent=2)
        print(args.output)
        return
    if args.samples < 400:
        parser.error("at least 400 samples required")
    if args.ego and not (args.manifest and args.settings):
        parser.error("normalized replay requires explicit --manifest and --settings")
    if not args.ego and any((args.manifest, args.settings, args.reference)):
        parser.error("--manifest, --settings and --reference require --ego")
    if args.ego and args.export_fixture_dir:
        parser.error("fixture export belongs to the independent synthetic run")
    result = dict(python=platform.python_version(), numpy=np.__version__, platform=platform.platform(),
                  processor=platform.processor(), methodology="full serialized M2/M3 step, including staging and resets; "
                  "parsing, fixture generation, scoring, instrumentation and I/O outside timing; GC enabled; no pacing",
                  simulator_audit=audit_simulator(args.simulator_examples),
                  source_sha256={name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in (
                      "vde/bias_removal.py", "vde/bias_feedback.py", "vde/state_estimator.py",
                      "benchmarks/m3_pipeline.py", "benchmarks/m3_end_to_end.py",
                      "benchmarks/m3_validation.py", "benchmarks/m2_robustness.py")})
    if args.ego:
        settings = PipelineSettings.from_dict(json.loads(args.settings.read_text(encoding="utf-8")))
        manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
        refs = read_references(args.reference) if args.reference else {}
        runner, score = PipelineRunner(settings), Score()
        for sample in read_normalized_ego(args.ego, manifest, settings):
            key = (sample.raw.frame_id.session_id, sample.raw.frame_id.sensor_epoch,
                   sample.m3_epoch, sample.raw.frame_id.cycle_id)
            score.observe(sample, runner.step(sample), refs.get(key), runner.retained_counts())
        result["normalized_replay"] = dict(settings=settings.as_dict(), **score.result())
    else:
        result["synthetic_cases"] = [run_synthetic(case, samples=args.samples, seed=args.seed) for case in CASES]
        result["memory_probe"] = memory_probe(args.samples, args.seed)
        if args.export_fixture_dir:
            export_synthetic_fixture(args.export_fixture_dir, samples=args.samples, seed=args.seed)
            result["independent_fixture_directory"] = str(args.export_fixture_dir)
    # Preserve earlier results. No automatic directories, overwrite, simulator changes.
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(args.output)


if __name__ == "__main__":
    main()
