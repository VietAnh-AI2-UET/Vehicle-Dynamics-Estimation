"""Reproducible offline M2 Monte Carlo and host runtime benchmark.

Run from repository root: python -m benchmarks.m2_robustness --help
Only ego GateSample objects enter M2. Truth remains in this validation module.
No runtime code modification, extra dependencies, conversion or resampling.
"""

import argparse
from collections import Counter, defaultdict
from dataclasses import asdict, dataclass, replace
import gc
import hashlib
from itertools import groupby
import json
from math import ceil, degrees, floor, radians, sqrt
import os
from pathlib import Path
import platform
import random
from statistics import fmean, median
import time
import tracemalloc

from vde.bias_removal import (
    BiasReason, GateSample, Signal, StandstillGateConfig, WheelProfile,
    YawBiasConfig, YawBiasInitializer, _above,
)


@dataclass(frozen=True)
class Experiment:
    trials: int = 300
    duration_s: float = 3.0
    seed: int = 20261110
    ac04_degps: float = 0.1
    runtime_updates: int = 20000


@dataclass(frozen=True)
class Scenario:
    name: str
    bias: float = 0.3                 # Validation quantities in deg/s.
    sigma: float = 0.01
    fraction: float = 0.0
    spike: float = 4.0
    spike_sign: str = "positive"
    quantization: float = 0.0
    rho: float = 0.0
    drift: float = 0.0                # deg/s per second.
    bias_step: float = 0.0
    step_t: float = 1.5
    missing: float = 0.0
    stale: float = 0.0
    source_hz: int = 100
    motion: str = "stationary"        # verified, bad_flag, hidden_rotation.
    actual_rotation: float = 0.0

    def truth_bias(self, t):
        return self.bias + self.drift * t + (self.bias_step if t >= self.step_t else 0.0)

    def actual_moving(self, t):
        return self.motion != "stationary" or (self.bias_step != 0 and t >= self.step_t)


def configurations():
    """Explicit synthetic profiles; base21 reproduces milestone-3 fixture."""
    gate = StandstillGateConfig(
        wheel_profile=WheelProfile.REQUIRED_ALL,
        vehicle_enter_mps=0.05, vehicle_exit_mps=0.10,
        wheel_enter_mps=0.04, wheel_exit_mps=0.08,
        entry_dwell_s=0.05, max_step_s=0.025,
        standstill_max_age_s=0.025, speed_max_age_s=0.025,
        yaw_max_age_s=0.025, yaw_window_samples=5, yaw_min_samples=5,
        yaw_min_span_s=0.04, yaw_max_range_radps=0.2, yaw_max_slope_radps2=10.0,
    )
    base = YawBiasConfig(
        gate=gate, window_samples=21, min_samples=21, min_span_s=0.20,
        min_inliers=16, min_inlier_ratio=0.8, min_inlier_span_s=0.16,
        mad_scale_factor=1.4826, inlier_sigma_multiplier=3.5,
        inlier_floor_radps=0.0002, max_robust_scale_radps=0.001,
        min_half_inliers=4, max_half_shift_radps=0.0005, accel_max_age_s=0.025,
    )
    return {
        "base21": base,
        "short11": replace(base, window_samples=11, min_samples=11, min_span_s=0.10,
                           min_inliers=8, min_inlier_span_s=0.08, min_half_inliers=2),
        "long101": replace(base, window_samples=101, min_samples=101, min_span_s=1.0,
                           min_inliers=80, min_inlier_span_s=0.8, min_half_inliers=20),
        "strict_gate21": replace(base, gate=replace(gate, yaw_max_range_radps=0.002,
                                                   yaw_max_slope_radps2=0.05)),
        "tight_quality21": replace(base, min_inlier_ratio=0.9, inlier_sigma_multiplier=2.5,
                                   max_robust_scale_radps=radians(0.02),
                                   max_half_shift_radps=radians(0.01)),
    }


def scenarios():
    cases = [Scenario(f"gauss_{sigma:g}_bias_{bias:g}", bias=bias, sigma=sigma)
             for sigma in (0.01, 0.05, 0.1, 0.2, 0.4) for bias in (-0.3, 0.0, 0.3)]
    cases += [Scenario(f"sparse_{sign}", fraction=0.05, spike_sign=sign)
              for sign in ("positive", "negative", "symmetric")]
    cases += [Scenario(f"outliers_{fraction:g}", fraction=fraction)
              for fraction in (0.1, 0.2, 0.35, 0.49, 0.6)]
    cases += [
        Scenario("asymmetric_small", fraction=0.25, spike=0.15, sigma=0.03),
        Scenario("quantized_0.02", bias=0.27, quantization=0.02),
        Scenario("quantized_0.2", bias=0.30, quantization=0.2),
        Scenario("ar1_0.9", sigma=0.05, rho=0.9),
        Scenario("ar1_0.99", sigma=0.05, rho=0.99),
        Scenario("drift_0.1", drift=0.1), Scenario("drift_0.5", drift=0.5),
        Scenario("postaccept_step", bias_step=0.3),
        Scenario("missing_0.03", missing=0.03), Scenario("stale_0.03", stale=0.03),
        Scenario("source50", source_hz=50),
        Scenario("moving_verified", motion="verified", actual_rotation=1.0),
        Scenario("moving_bad_flag", motion="bad_flag", actual_rotation=1.0),
        Scenario("hidden_rotation", motion="hidden_rotation", actual_rotation=0.3),
    ]
    return cases


SENSITIVITY_CASES = frozenset({
    "gauss_0.01_bias_0.3", "gauss_0.05_bias_0.3", "gauss_0.1_bias_0.3",
    "sparse_positive", "outliers_0.2", "ar1_0.9", "drift_0.5", "source50",
})


def seed_for(seed, name, trial):
    """Stable across processes; same scenario/trial is paired across profiles."""
    return int.from_bytes(hashlib.sha256(f"{seed}:{name}:{trial}".encode()).digest()[:8], "big")


def ego_stream(case, seed, duration_s):
    """Synthesize synchronized SI ego data; held 50 Hz values stay unchanged.

    AR(1) sigma is stationary marginal SD, initialized in that distribution.
    Independent noise/spike/fault RNG streams avoid consumption coupling.
    """
    noise_rng, spike_rng, fault_rng = (random.Random(seed + k) for k in (0, 1, 2))
    noise = noise_rng.gauss(0.0, case.sigma)
    held = None
    source_divisor = 100 // case.source_hz
    for i in range(ceil(duration_s * 100)):
        t = round(i / 100, 8)
        if i % source_divisor == 0:
            source_t = t
            if i:
                noise = case.rho * noise + noise_rng.gauss(0.0, case.sigma * sqrt(1 - case.rho ** 2))
            spike = 0.0
            if spike_rng.random() < case.fraction:
                sign = -1 if case.spike_sign == "negative" else 1
                if case.spike_sign == "symmetric":
                    sign = spike_rng.choice((-1, 1))
                spike = sign * case.spike
            value = case.truth_bias(t) + case.actual_rotation + noise + spike
            if case.quantization:
                value = round(value / case.quantization) * case.quantization
            moving = case.actual_moving(t)
            visible_motion = moving and case.motion != "hidden_rotation"
            speed = 10.0 if visible_motion else 0.0
            standstill = not visible_motion or case.motion == "bad_flag"
            r = Signal(radians(value), True, source_t)
            if fault_rng.random() < case.missing:
                r = None
            elif fault_rng.random() < case.stale:
                r = replace(r, source_t=round(t - 0.1, 8))
            held = (Signal(standstill, True, source_t), Signal(speed, True, source_t), r,
                    tuple(Signal(speed, True, source_t) for _ in range(4)))
        yield GateSample(t, *held)


class ObservedInitializer(YawBiasInitializer):
    """Offline window capture only; all acceptance/correction remains unchanged."""

    def __init__(self, config):
        super().__init__(config)
        self.first_window = None
        self.accepted_window = None
        self.first_quality_reason = None
        self.quality_rejections = Counter()

    def _candidate(self):
        reason = super()._candidate()
        eligible = (len(self._window) >= self.config.min_samples
                    and self._diagnostics.span_s + 1e-12 >= self.config.min_span_s)
        if eligible:
            if self.first_window is None:
                self.first_window = tuple(self._window)
                self.first_quality_reason = reason.value if reason else "accepted"
            if reason is None:
                self.accepted_window = tuple(self._window)
            else:
                self.quality_rejections[reason.value] += 1
        return reason


def aggregate(points, cfg):
    values = [r for _, r in points]
    center = median(values)
    scale = cfg.mad_scale_factor * median(abs(r - center) for r in values)
    cutoff = max(cfg.inlier_sigma_multiplier * scale, cfg.inlier_floor_radps)
    # Match runtime's floating boundary tolerance, not a different MAD method.
    inliers = [r for r in values if not _above(abs(r - center), cutoff)]
    return {"mean": fmean(values), "median": center, "mad_inlier_mean": fmean(inliers)}


def run_trial(case, cfg, exp, trial):
    seed = seed_for(exp.seed, case.name, trial)
    estimator = ObservedInitializer(cfg)
    gate_reasons, before_accept_reasons = Counter(), Counter()
    first_gate_t, acceptance_t = None, None
    steps_before_accept = 0
    first_window_errors, accepted_errors = {}, {}
    false_motion = False
    final_t = 0.0
    for sample in ego_stream(case, seed, exp.duration_s):
        result = estimator.update(sample)
        final_t = sample.t
        gate_reasons[result.gate.reason.value] += 1
        if first_gate_t is None and result.gate.qualified:
            first_gate_t = sample.t
        if acceptance_t is None:
            steps_before_accept += 1
            before_accept_reasons[result.gate.reason.value] += 1
        if acceptance_t is None and result.reason is BiasReason.ACCEPTED:
            acceptance_t = sample.t
            estimates = aggregate(estimator.accepted_window, cfg)
            assert abs(estimates["mad_inlier_mean"] - result.bias_r) < 1e-12
            accepted_errors = {method: degrees(value) - case.truth_bias(sample.t)
                               for method, value in estimates.items()}
            false_motion = case.actual_moving(sample.t)
    if estimator.first_window is not None:
        target = case.truth_bias(estimator.first_window[-1][0])
        first_window_errors = {method: degrees(value) - target
                               for method, value in aggregate(estimator.first_window, cfg).items()}
    terminal_errors = {}
    if estimator.accepted_window is not None:
        terminal_errors = {method: degrees(value) - case.truth_bias(final_t)
                           for method, value in aggregate(estimator.accepted_window, cfg).items()}
    return {
        "trial": trial, "seed": seed, "accepted": acceptance_t is not None,
        "acceptance_t_s": acceptance_t, "first_gate_t_s": first_gate_t,
        "false_motion": false_motion, "first_window_errors": first_window_errors,
        "accepted_errors": accepted_errors, "terminal_errors": terminal_errors,
        "first_quality_reason": estimator.first_quality_reason,
        "quality_rejections": dict(estimator.quality_rejections),
        "gate_reasons": dict(gate_reasons), "preaccept_gate_reasons": dict(before_accept_reasons),
        "preaccept_updates": steps_before_accept,
    }


def quantile(values, p):
    """Sorted linear interpolation at (n-1)*p; no observations -> None."""
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * p
    lo, hi = floor(index), ceil(index)
    return ordered[lo] + (ordered[hi] - ordered[lo]) * (index - lo)


def wilson(successes, total):
    if not total:
        return None
    z = 1.959963984540054
    p = successes / total
    denom = 1 + z * z / total
    center = (p + z * z / (2 * total)) / denom
    radius = z * sqrt(p * (1 - p) / total + z * z / (4 * total ** 2)) / denom
    return [max(0.0, center - radius), min(1.0, center + radius)]


def error_metrics(errors):
    absolute = [abs(e) for e in errors]
    if not errors:
        return {"n": 0, "mae": None, "rmse": None, "median_abs": None, "p95_abs": None, "worst_abs": None}
    return {"n": len(errors), "mae": fmean(absolute), "rmse": sqrt(fmean(e * e for e in errors)),
            "median_abs": median(absolute), "p95_abs": quantile(absolute, 0.95), "worst_abs": max(absolute)}


def within_target(error, target):
    """Inclusive target with the runtime's numerical roundoff convention."""
    return not _above(abs(error), target)


def summarize(trials, exp):
    total = len(trials)
    accepted = sum(t["accepted"] for t in trials)
    windows = sum(bool(t["first_window_errors"]) for t in trials)
    false_motion = sum(t["false_motion"] for t in trials)
    preaccept_updates = sum(t["preaccept_updates"] for t in trials)
    gate_counts, quality_counts, first_quality = Counter(), Counter(), Counter()
    for t in trials:
        gate_counts.update(t["preaccept_gate_reasons"])
        quality_counts.update(t["quality_rejections"])
        if t["first_quality_reason"]:
            first_quality[t["first_quality_reason"]] += 1
    methods = {}
    for method in ("mean", "median", "mad_inlier_mean"):
        first = [t["first_window_errors"][method] for t in trials if t["first_window_errors"]]
        errors = [t["accepted_errors"][method] for t in trials if t["accepted"]]
        terminal = [t["terminal_errors"][method] for t in trials if t["accepted"]]
        passes = sum(within_target(e, exp.ac04_degps) for e in errors)
        window_passes = sum(within_target(e, exp.ac04_degps) for e in first)
        terminal_passes = sum(within_target(e, exp.ac04_degps) for e in terminal)
        methods[method] = {
            "first_window": error_metrics(first), "accepted": error_metrics(errors),
            "terminal": error_metrics(terminal),
            "first_window_pass_all_trials": window_passes / total,
            "terminal_pass_all_trials": terminal_passes / total,
            "accepted_ac04_pass_count": passes, "ac04_pass_all_trials": passes / total,
            "ac04_pass_accepted_only": passes / accepted if accepted else None,
            "ac04_all_trials_wilson95": wilson(passes, total),
            "bad_acceptance_count": len(errors) - passes,
        }
    times = [t["acceptance_t_s"] for t in trials if t["accepted"]]
    return {
        "trials": total, "accepted": accepted, "accepted_rate": accepted / total,
        "nonconvergence_rate": 1 - accepted / total,
        "acceptance_wilson95": wilson(accepted, total),
        "first_window_trials": windows, "no_window_rate": 1 - windows / total,
        "false_motion_count": false_motion, "false_motion_rate_all_trials": false_motion / total,
        "false_motion_wilson95": wilson(false_motion, total),
        "acceptance_t_median_s": quantile(times, 0.5), "acceptance_t_p95_s": quantile(times, 0.95),
        "acceptance_t_worst_s": max(times) if times else None,
        "first_gate_t_median_s": quantile([t["first_gate_t_s"] for t in trials if t["first_gate_t_s"] is not None], 0.5),
        "preaccept_updates": preaccept_updates, "preaccept_gate_reasons": dict(gate_counts),
        "candidate_rejections": dict(quality_counts), "first_window_quality": dict(first_quality),
        "methods": methods,
    }


def runtime_benchmark(cfg, count):
    """Time only update(), with input generation outside timer/tracemalloc.

    No instrumentation subclass in timing. GC remains enabled. Separate memory
    pass excludes sample storage and latency arrays; reports traced Python heap.
    """
    cases = {
        "locked_standstill": Scenario("runtime_clean"),
        "moving_uninitialized": Scenario("runtime_move", motion="verified", actual_rotation=1.0),
        "rejected_candidates": Scenario("runtime_reject", sigma=0.15),
    }
    results = {}
    for name, case in cases.items():
        duration = count / 100
        inputs = list(ego_stream(case, 1729, duration))
        if name == "rejected_candidates":
            # Force steady candidate rejection rather than eventually locking
            # after a lucky Gaussian window during a long timing experiment.
            inputs = [replace(s, r=Signal(0.005 if i % 2 else -0.005, True, s.t))
                      for i, s in enumerate(inputs)]
        estimator = YawBiasInitializer(cfg)
        # Warm the interpreter, then reset so initialization is also measured.
        for s in inputs[:min(1000, len(inputs))]:
            estimator.update(s)
        estimator.reset("timed run")
        latencies, stages = [], defaultdict(list)
        for s in inputs:
            start = time.perf_counter_ns()
            result = estimator.update(s)
            elapsed = (time.perf_counter_ns() - start) / 1000
            latencies.append(elapsed)
            stages[result.state.value].append(elapsed)
        def latency_stats(values):
            return {"n": len(values), "p50_us": quantile(values, 0.50),
                    "p95_us": quantile(values, 0.95), "p99_us": quantile(values, 0.99),
                    "max_us": max(values), "over_10ms": sum(v > 10000 for v in values)}
        timing = latency_stats(latencies)
        timing["by_state"] = {state: latency_stats(values) for state, values in stages.items()}
        estimator = YawBiasInitializer(cfg)
        gc.collect()
        tracemalloc.start()
        checkpoints = []
        max_window = max_gate = max_sources = 0
        for i, s in enumerate(inputs):
            result = estimator.update(s)
            max_window = max(max_window, len(estimator._window))
            max_gate = max(max_gate, len(estimator._gate._yaw))
            max_sources = max(max_sources, len(estimator._health_sources))
            if i in (len(inputs) // 4, len(inputs) // 2, len(inputs) - 1):
                current, peak = tracemalloc.get_traced_memory()
                checkpoints.append({"updates": i + 1, "current_bytes": current, "peak_bytes": peak})
        current, peak = tracemalloc.get_traced_memory()
        tracemalloc.stop()
        results[name] = {"latency": timing, "traced_heap_peak_bytes": peak,
                         "heap_checkpoints": checkpoints, "max_candidate_points": max_window,
                         "max_gate_points": max_gate, "max_axis_sources": max_sources}
    return results


def manifest(exp, profiles, cases):
    return {
        "experiment": asdict(exp), "profiles": {n: asdict(c) for n, c in profiles.items()},
        "scenarios": [asdict(c) for c in cases],
        "seed_rule": "uint64 big-endian SHA256(f'{master_seed}:{scenario_name}:{trial_index}')[:8]",
        "units": "errors deg/s; simulation time seconds; latency microseconds; memory bytes",
        "comparisons": "first eligible qualified window regardless of quality; accepted window under common MAD quality policy",
        "truth_target": "instantaneous injected sensor bias at window last-source time or acceptance processing time; terminal bias at final grid time",
        "python": platform.python_version(), "implementation": platform.python_implementation(),
        "platform": platform.platform(), "machine": platform.machine(), "processor": platform.processor(),
        "logical_cpus": os.cpu_count(), "gc_enabled": gc.isenabled(),
        "perf_counter": vars(time.get_clock_info("perf_counter")),
        "sha256": {p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
                   for p in ("vde/bias_removal.py", "benchmarks/m2_robustness.py")},
    }


def table_markdown(summary):
    lines = ["# Generated M2 benchmark tables", "", "Errors in deg/s; times in simulated seconds.", "",
             "Acceptance screening is shared for all methods. Errors are conditional on available windows; coverage and all-trial pass are shown.", ""]
    for stage in ("first_window", "accepted", "terminal"):
        lines += [f"## {stage}", "", "| Profile / scenario | Method | trials | available | accept % | no-window % | MAE | RMSE | median abs | p95 abs | worst abs | AC04 all-trial % | t50 / t95 |", "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|"]
        for key, row in summary.items():
            for method, data in row["methods"].items():
                metrics = data[stage]
                def fmt(v):
                    return "NA" if v is None else f"{v:.5f}"
                stage_pass = data[{"first_window": "first_window_pass_all_trials",
                                   "accepted": "ac04_pass_all_trials",
                                   "terminal": "terminal_pass_all_trials"}[stage]]
                lines.append(f"| {key} | {method} | {row['trials']} | {metrics['n']} | {100*row['accepted_rate']:.1f} | {100*row['no_window_rate']:.1f} | "
                             + " | ".join(fmt(metrics[k]) for k in ("mae", "rmse", "median_abs", "p95_abs", "worst_abs"))
                             + f" | {100*stage_pass:.1f} | {fmt(row['acceptance_t_median_s'])} / {fmt(row['acceptance_t_p95_s'])} |")
        lines.append("")
    return "\n".join(lines)


def rescore(source, output):
    """Recompute offline metrics without regenerating or altering any trials."""
    source_manifest = json.loads((source / "manifest.json").read_text(encoding="utf-8"))
    exp = Experiment(**source_manifest["experiment"])
    # Require a completed source run, including its separately measured runtime.
    runtime = (source / "runtime.json").read_bytes()
    summary = {}
    with (source / "trials.jsonl").open(encoding="utf-8") as raw:
        rows = (json.loads(line) for line in raw)
        for key, group in groupby(rows, key=lambda x: f"{x['profile']}/{x['scenario']}"):
            trials = list(group)
            if len(trials) != exp.trials:
                raise ValueError(f"incomplete trial group: {key}")
            summary[key] = summarize(trials, exp)
    source_manifest["generation_sha256"] = source_manifest.pop("sha256")
    source_manifest["rescoring_sha256"] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    source_manifest["raw_trial_source"] = str(source / "trials.jsonl")
    source_manifest["raw_trial_sha256"] = hashlib.sha256((source / "trials.jsonl").read_bytes()).hexdigest()
    source_manifest["rescoring_note"] = "Inclusive target uses 1e-12 numerical boundary tolerance; raw errors and runtime untouched."
    output.mkdir(parents=True)
    (output / "manifest.json").write_text(json.dumps(source_manifest, indent=2), encoding="utf-8")
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    (output / "tables.md").write_text(table_markdown(summary), encoding="utf-8")
    (output / "runtime.json").write_bytes(runtime)
    print(f"Rescored {len(summary)} cells from unchanged trial records: {output}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=300)
    parser.add_argument("--duration-s", type=float, default=3.0)
    parser.add_argument("--seed", type=int, default=20261110)
    parser.add_argument("--ac04-degps", type=float, default=0.1)
    parser.add_argument("--runtime-updates", type=int, default=20000)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--scenarios", nargs="+", help="Optional exact scenario names")
    parser.add_argument("--profiles", nargs="+", help="Optional exact profile names")
    parser.add_argument("--rescore-from", type=Path, help="Recompute metrics from a completed output directory")
    args = parser.parse_args()
    if args.trials < 1 or args.duration_s <= 0 or args.runtime_updates < 100 or args.ac04_degps <= 0:
        parser.error("trials/duration/target must be positive; runtime-updates >= 100")
    if args.output.exists():
        parser.error("output already exists; use a new directory to preserve previous results")
    if args.rescore_from:
        rescore(args.rescore_from, args.output)
        return
    exp = Experiment(args.trials, args.duration_s, args.seed, args.ac04_degps, args.runtime_updates)
    profiles, cases = configurations(), scenarios()
    if args.profiles:
        if set(args.profiles) - set(profiles):
            parser.error("unknown profile")
        profiles = {n: c for n, c in profiles.items() if n in args.profiles}
    if args.scenarios:
        if set(args.scenarios) - {c.name for c in cases}:
            parser.error("unknown scenario")
        cases = [c for c in cases if c.name in args.scenarios]
    args.output.mkdir(parents=True)
    (args.output / "manifest.json").write_text(json.dumps(manifest(exp, profiles, cases), indent=2), encoding="utf-8")
    summary = {}
    with (args.output / "trials.jsonl").open("w", encoding="utf-8") as raw:
        for profile, cfg in profiles.items():
            for case in cases:
                if profile != "base21" and not args.scenarios and case.name not in SENSITIVITY_CASES:
                    continue
                trials = []
                for index in range(exp.trials):
                    result = run_trial(case, cfg, exp, index)
                    trials.append(result)
                    raw.write(json.dumps({"profile": profile, "scenario": case.name, **result}) + "\n")
                key = f"{profile}/{case.name}"
                summary[key] = summarize(trials, exp)
                raw.flush()
                print(f"{key}: accepted {summary[key]['accepted']}/{exp.trials}", flush=True)
    (args.output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    (args.output / "tables.md").write_text(table_markdown(summary), encoding="utf-8")
    runtime = {n: runtime_benchmark(cfg, exp.runtime_updates) for n, cfg in profiles.items() if n in ("base21", "long101")}
    (args.output / "runtime.json").write_text(json.dumps(runtime, indent=2), encoding="utf-8")
    print(f"Complete: {len(summary)} cells, {len(summary)*exp.trials} trials. Outputs: {args.output}", flush=True)


if __name__ == "__main__":
    main()
