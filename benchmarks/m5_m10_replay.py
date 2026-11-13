"""Reproducible offline M5 diagnostic; default M10 path never injects ay.

python -m benchmarks.m5_m10_replay --handoff data/vde_m10_v0_straight_circle/vde_sim --output capture.json
"""

import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import platform

from .m10_v0_replay import DEFAULT_HANDOFF, RUNS, normalized_observations, read_contract, settings_for_run
from .m5_replay_adapter import M5ReplayRunner
from .m3_end_to_end import synthetic_settings
from vde.bias_removal import _finite_number
from vde.excitation_gate import ExcitationConfig, ExcitationReason, TemporalExcitationConfig
from vde.excitation_richness import RichnessConfig, RichnessReason


SCHEMA = "M5_M10_REPLAY_DIAGNOSTICS_V1"
PROFILE = "M5_2B_RESEARCH_V1"


def experimental_settings():
    """Exactly the 2B settings, including variation=0.1 (not relaxed 3A)."""
    return (TemporalExcitationConfig(ExcitationConfig(.03, .03, .03, .03, .2, .02, 1e-9), 3, 7., .5, 1e-6),
            RichnessConfig(.1, 12, 4, 2., .03, .02, 1., 1., 50., 50., .1, .1, .1))


class Statistics:
    def __init__(self):
        self.n = self.missing = 0
        self.total = 0.
        self.low = self.high = None

    def add(self, value):
        if not _finite_number(value):
            self.missing += 1
            return
        self.n += 1
        self.total += value
        self.low = value if self.low is None else min(self.low, value)
        self.high = value if self.high is None else max(self.high, value)

    def result(self):
        return dict(evaluated=self.n, unavailable=self.missing, min=self.low,
                    max=self.high, mean=self.total/self.n if self.n else None)


class ReplayDiagnostics:
    """Stream-independent observer; never supplies inputs to a gate.

    Timing counts include blocked frames, and do not imply admitted evidence.
    No wall-clock performance measurements enter deterministic JSON summaries.
    """

    def __init__(self):
        self.cycles = self.opens = self.admitted = self.warmup = self.resets = self.clears = 0
        self.reasons, self.prerequisites, self.health, self.yaw_modes = (Counter() for _ in range(4))
        self.expiry, self.occupancy, self.reset_reasons = Counter(), Counter(), Counter()
        self.vy_age, self.yaw_age = Statistics(), Statistics()
        self.metrics = {name: Statistics() for name in ("strength", "singular_ratio", "variation")}
        self.timing = {name: Counter() for name in ("speed", "yaw", "handwheel", "raw_ay", "vy_evidence")}
        self.last = {}
        self.previous_occupancy = 0
        self.previous_identity = None
        self.yaw_unavailable = self.yaw_expired = 0
        self.window_clear_cycles = 0
        self.correction_max_age_s = experimental_settings()[0].entry.correction_max_age_s

    def observe(self, sample, pipeline, adapted):
        d = adapted.decision
        self.cycles += 1
        self.opens += int(d.gate_open)
        self.reasons[d.reason.value] += 1
        self.prerequisites.update(adapted.prerequisites)
        self.health[pipeline.estimate.health.value if pipeline.estimate else "unavailable"] += 1
        self.yaw_modes[adapted.yaw_mode.value] += 1
        self.expiry[adapted.yaw_expiry_reason.value if adapted.yaw_expiry_reason else "none"] += 1
        correction = adapted.frame.r_corr.correction
        self.yaw_unavailable += int(correction is None)
        age = sample.raw.t-correction.information_t if correction and _finite_number(correction.information_t) else None
        self.yaw_age.add(age)
        self.yaw_expired += int(age is not None and age > self.correction_max_age_s)
        self.vy_age.add(sample.raw.t-adapted.vy.signal.source_t if adapted.vy else None)
        self.admitted += int(d.observation_added)
        self.occupancy[str(d.observations)] += 1
        self.warmup += int(d.reason is RichnessReason.WARMUP or
                           (d.reason is ExcitationReason.DWELL_PENDING and d.window_reason is RichnessReason.WARMUP))
        reset = d.reason in (ExcitationReason.INVALID_FRAME, ExcitationReason.IDENTITY_CHANGED,
                            ExcitationReason.CYCLE_DISCONTINUITY, ExcitationReason.TIME_DISCONTINUITY,
                            RichnessReason.VY_INVALID, RichnessReason.SOURCE_DISCONTINUITY,
                            RichnessReason.LOW_SPEED, RichnessReason.NUMERIC_FAILURE)
        if reset:
            self.resets += 1
            self.reset_reasons[d.reason.value] += 1
        self.window_clear_cycles += int(reset or not (d.temporal.gate_open or
                                                       d.temporal.reason is ExcitationReason.DWELL_PENDING))
        self.clears += int(self.previous_occupancy > 0 and d.observations == 0)
        self.previous_occupancy = d.observations
        for name, stats in self.metrics.items():
            stats.add(getattr(d, name))
        identity = (sample.raw.frame_id.session_id, sample.raw.frame_id.sensor_epoch, sample.m3_epoch)
        if identity != self.previous_identity:
            self.last.clear()
        self.previous_identity = identity
        sources = dict(speed=sample.raw.ego.v, yaw=sample.raw.ego.r,
                       handwheel=sample.steering_wheel_angle, raw_ay=sample.raw.ay,
                       vy_evidence=adapted.vy.signal if adapted.vy else None)
        for name, signal in sources.items():
            counts = self.timing[name]
            if signal is None or not _finite_number(signal.source_t):
                counts["unavailable"] += 1
                continue
            timestamp = signal.source_t
            previous = self.last.get(name)
            if previous is None:
                counts["first"] += 1
            elif timestamp > previous[0]:
                counts["advance"] += 1
            elif timestamp == previous[0]:
                counts["hold"] += 1
                if signal.value != previous[1]:
                    counts["changed_value_on_hold"] += 1
            else:
                counts["backward"] += 1
            self.last[name] = timestamp, signal.value

    def result(self):
        return dict(total_cycles=self.cycles, final_open=self.opens, final_closed=self.cycles-self.opens,
                    open_rate=self.opens/self.cycles if self.cycles else None,
                    closed_rate=(self.cycles-self.opens)/self.cycles if self.cycles else None,
                    final_reasons=dict(self.reasons), adapter_prerequisites=dict(self.prerequisites),
                    m3_health=dict(self.health), yaw_correction_modes=dict(self.yaw_modes),
                    yaw_expiry_reasons=dict(self.expiry), yaw_correction_unavailable=self.yaw_unavailable,
                    yaw_evidence_expired=self.yaw_expired, yaw_evidence_age_s=self.yaw_age.result(),
                    vy_evidence_age_s=self.vy_age.result(), observations_admitted=self.admitted,
                    window_occupancy=dict(self.occupancy), window_warmup_cycles=self.warmup,
                    reset_cycles=self.resets, reset_reasons=dict(self.reset_reasons),
                    window_clear_cycles=self.window_clear_cycles,
                    evidence_clear_events=self.clears,
                    metrics={name: stats.result() for name, stats in self.metrics.items()},
                    source_timing={name: dict(counts) for name, counts in self.timing.items()})


def summarize_stream(settings, samples):
    """Default adapter only; normalized input independent of M10 file layout."""
    temporal, richness = experimental_settings()
    runner = M5ReplayRunner(settings, temporal, richness)
    diagnostics = ReplayDiagnostics()
    for sample in samples:
        outcome = runner.step(sample)
        diagnostics.observe(sample, outcome.pipeline, outcome.m5)
    return diagnostics.result()


def file_identity(run_dir):
    """Audit hashes only; GT/truth bytes never enter normalization or runtime."""
    meta = json.loads((run_dir/"meta.json").read_text(encoding="utf-8"))
    files = {}
    for name in ("ego.csv", "nominal_params.csv", "gt.csv", "truth.csv", "meta.json"):
        digest = hashlib.sha256((run_dir/name).read_bytes()).hexdigest()
        declared = meta.get("sha256", {}).get(name)
        if declared is not None and digest != declared:
            raise ValueError(f"handoff hash mismatch: {name}")
        files[name] = dict(sha256=digest, matches_declared_hash=(digest == declared if declared else None))
    return files


def replay_handoff(handoff=DEFAULT_HANDOFF, scenarios=RUNS):
    handoff = Path(handoff)
    temporal, richness = experimental_settings()
    results = []
    for name in scenarios:
        if name not in RUNS:
            raise ValueError(f"unsupported scenario: {name}")
        directory = handoff/"out"/name
        required = [handoff/"README_DATA.md", handoff/"load_min.py"] + [directory/n for n in
                    ("ego.csv", "nominal_params.csv", "gt.csv", "truth.csv", "meta.json")]
        missing = [str(path) for path in required if not path.is_file()]
        item = dict(scenario=name, status="pending", missing_files=missing, summary=None, settings=None)
        if not missing:
            try:
                contract = read_contract(directory)
                settings = settings_for_run(directory)  # Original R, wait_for_seed.
                identity = file_identity(directory)
                summary = summarize_stream(settings, (o.ego for o in normalized_observations(
                    directory, contract, settings.ekf.coordinate_contract)))
                item.update(status="completed", handoff_run_id=contract.run_id, files=identity,
                            settings=settings.as_dict(), summary=summary)
            except (ValueError, KeyError, TypeError, OSError) as error:
                item.update(status="invalid", error=f"{type(error).__name__}: {error}")
        results.append(item)
    statuses = {item["status"] for item in results}
    status = "completed" if statuses == {"completed"} else "pending" if statuses == {"pending"} else "incomplete"
    defaults = synthetic_settings("straight").as_dict()
    defaults["nominal"] = None  # Must come from handoff, never substitute synthetic vehicle values.
    return dict(schema_version=SCHEMA, replay_status=status,
                handoff=dict(path=str(handoff.resolve()), expected_generator="m10-v0.1", installed=handoff.is_dir()),
                m5_profile=dict(name=PROFILE, temporal=asdict(temporal), richness=asdict(richness)),
                m2_m3_profile="original_baseline_wait_for_seed", scenarios=results,
                m2_m3_defaults_without_nominal=defaults,
                environment=dict(python=platform.python_version()),
                synthetic_regression=None)


def write_summary(path, summary):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    # Stable formatting; no timestamps, elapsed latency, or nonstandard NaN tokens.
    path.write_text(json.dumps(summary, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--handoff", type=Path, default=DEFAULT_HANDOFF)
    parser.add_argument("--scenario", action="append", choices=RUNS, help="Repeat to select scenarios; default: all three")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--synthetic-regression", action="store_true", help="Add a separately labeled corrected synthetic control")
    args = parser.parse_args()
    summary = replay_handoff(args.handoff, tuple(dict.fromkeys(args.scenario or RUNS)))
    if args.synthetic_regression:
        from .m5_synthetic import diagnostic_regression
        summary["synthetic_regression"] = diagnostic_regression()
    write_summary(args.output, summary)
    print(f"{summary['replay_status']}: {args.output.resolve()}")
    return 0 if summary["replay_status"] == "completed" else 2


if __name__ == "__main__":
    raise SystemExit(main())
