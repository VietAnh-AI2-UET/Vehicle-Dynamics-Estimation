"""M3 multi-seed robustness/integrity experiments and repeated host profiling.

All truth and mismatch definitions live in this offline module. Runtime M2/M3
and their policies remain unchanged. Numeric values are synthetic experiments.
Run from repository root: python -m benchmarks.m3_robustness --help
"""

import argparse
from collections import Counter
import cProfile
from dataclasses import asdict, dataclass, replace
import gc
import hashlib
import json
from math import atan2, degrees, isfinite, radians, sin, sqrt
from pathlib import Path
import platform
import pstats
from time import get_clock_info, perf_counter_ns, thread_time_ns

import numpy as np

from .m3_end_to_end import synthetic_settings, synthetic_stream
from .m3_pipeline import EgoSample, PipelineRunner
from vde.bias_feedback import FeedbackAction, FeedbackReason, FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal


@dataclass(frozen=True)
class Case:
    name: str
    maneuver: str = "constant"
    speed_mps: float = 15.
    cf_factor: float = 1.
    cr_factor: float = 1.
    mass_factor: float = 1.
    inertia_factor: float = 1.
    steering_gain: float = 1.
    steering_zero_rad: float = 0.
    noise_sd_radps: float = 1e-4
    noise_rho: float = 0.
    drift_degps_per_s: float = 0.
    declared_noise_sd_radps: float | None = None
    moving_start: bool = False
    step_start_s: float = 1.

    def __post_init__(self):
        for name in ("speed_mps", "cf_factor", "cr_factor", "mass_factor", "inertia_factor", "steering_gain"):
            if not isfinite(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"positive finite {name} required")
        if not isfinite(self.noise_sd_radps) or self.noise_sd_radps < 0 or not -1 < self.noise_rho < 1:
            raise ValueError("finite noise SD >=0 and stationary AR coefficient required")
        if not isfinite(self.steering_zero_rad) or not isfinite(self.drift_degps_per_s):
            raise ValueError("finite steering zero/drift required")
        if not isfinite(self.step_start_s) or self.step_start_s < 0:
            raise ValueError("nonnegative finite step start required")
        if self.declared_noise_sd_radps is not None and (
                not isfinite(self.declared_noise_sd_radps) or self.declared_noise_sd_radps <= 0):
            raise ValueError("positive declared gyro noise required")


def cases():
    result = [Case("nominal_"+m, maneuver=m) for m in ("straight", "constant", "step", "sine")]
    for name, field, maneuvers in (
            ("cf", "cf_factor", ("constant", "sine")),
            ("cr", "cr_factor", ("constant", "sine")),
            ("mass", "mass_factor", ("sine",)),
            ("inertia", "inertia_factor", ("step",))):
        for factor in (.8, 1.2):
            for maneuver in maneuvers:
                result.append(Case(f"{name}_{factor}_{maneuver}", maneuver=maneuver, **{field: factor}))
    for gain in (.9, 1.1):
        for maneuver in ("constant", "sine"):
            result.append(Case(f"steer_gain_{gain}_{maneuver}", maneuver=maneuver, steering_gain=gain))
    for zero in (-.001, .001):
        for maneuver in ("constant", "sine"):
            result.append(Case(f"steer_zero_{zero}_{maneuver}", maneuver=maneuver, steering_zero_rad=zero))
    for sd in (.0005, .002):
        result.append(Case(f"noise_{sd}_baseline_R", noise_sd_radps=sd, moving_start=True))
        result.append(Case(f"noise_{sd}_declared_R", noise_sd_radps=sd,
                           declared_noise_sd_radps=sd, moving_start=True))
    for drift in (-.1, -.02, .02, .1):
        result.append(Case(f"drift_{drift}", drift_degps_per_s=drift))
    for rho in (.9, .99):
        for maneuver in ("constant", "sine"):
            result.append(Case(f"correlated_{rho}_{maneuver}", maneuver=maneuver, noise_rho=rho))
    for speed in (3., 5., 10., 25., 35.):
        for maneuver in ("constant", "sine"):
            result.append(Case(f"speed_{speed}_{maneuver}", maneuver=maneuver, speed_mps=speed))
    result.append(Case("compound", maneuver="sine", cf_factor=.8, cr_factor=1.2,
                       steering_zero_rad=.001, noise_sd_radps=.0005,
                       noise_rho=.9, drift_degps_per_s=.02))
    # Targeted follow-up: the original t=1 step settled before the t=2
    # inertia fault. Excite AFTER the fault rather than infer robustness from
    # a physically uninformative steady-state comparison. Preserve old cases.
    result.extend(Case(name, maneuver="step", inertia_factor=factor, step_start_s=2.5)
                  for name, factor in (("nominal_late_step", 1.), ("inertia_0.8_late_step", .8),
                                       ("inertia_1.2_late_step", 1.2)))
    return result


def settings_for(case):
    settings = synthetic_settings("moving_startup" if case.moving_start else "straight")
    if case.declared_noise_sd_radps is not None:
        settings = replace(settings, ekf=replace(settings.ekf, yaw_variance=case.declared_noise_sd_radps**2))
    return settings


def plant_derivative(state, speed, delta, p):
    """Independent two-state plant; no runtime estimator calls or GT imports."""
    vy, r = state
    ff = p.cf_n_per_rad * (delta-atan2(vy+p.lf_m*r, speed))
    fr = -p.cr_n_per_rad * atan2(vy-p.lr_m*r, speed)
    return np.array([(ff+fr)/p.mass_kg-speed*r, (p.lf_m*ff-p.lr_m*fr)/p.inertia_kgm2])


def advance_plant(state, speed, delta, p):
    for _ in range(10):
        state = state + .001*plant_derivative(state + .0005*plant_derivative(state, speed, delta, p), speed, delta, p)
    return state


def equilibrium(p, speed, delta):
    """Offline Newton solution of steady plant force balance, not sensor input."""
    x = np.zeros(2)
    for _ in range(30):
        residual = plant_derivative(x, speed, delta, p)
        if np.linalg.norm(residual) < 1e-12:
            return x
        jac = np.empty((2, 2))
        for j in range(2):
            perturb = np.zeros(2)
            perturb[j] = 1e-6
            jac[:, j] = (plant_derivative(x+perturb, speed, delta, p)
                         - plant_derivative(x-perturb, speed, delta, p))/2e-6
        x -= np.linalg.solve(jac, residual)
    raise ValueError("steady plant did not converge")


def experiment_stream(case, *, samples, seed):
    """Yield ego and validation truth separately; mismatch starts at t=2 s.

    Fixture speed/wheels/standstill are prescribed channels, not reconstructions
    of missing Member A signals. Wheels are not independent yaw witnesses here.
    """
    settings = settings_for(case)
    p = settings.nominal
    changed = replace(p, cf_n_per_rad=p.cf_n_per_rad*case.cf_factor,
                      cr_n_per_rad=p.cr_n_per_rad*case.cr_factor,
                      mass_kg=p.mass_kg*case.mass_factor, inertia_kgm2=p.inertia_kgm2*case.inertia_factor)
    rng = np.random.default_rng(seed)
    x, last_delta = np.zeros(2), 0.
    noise = None
    amplitude = min(.02, .015*(15./case.speed_mps)**2)
    for i in range(samples):
        t = round(i*.01, 8)
        actual = changed if t >= 2. else p
        if i:
            x = advance_plant(x, case.speed_mps, last_delta, actual)
        stopped = not case.moving_start and t < .4
        speed = 0. if stopped else case.speed_mps
        delta = 0.
        if not stopped:
            if case.maneuver == "constant":
                delta = amplitude
            elif case.maneuver == "step":
                delta = amplitude if t >= case.step_start_s else 0.
            elif case.maneuver == "sine":
                delta = amplitude*sin(1.4*max(0., t-1.))
            elif case.maneuver != "straight":
                raise ValueError("unknown maneuver")
        last_delta = delta
        draw = rng.normal()
        noise = (case.noise_sd_radps*draw if noise is None else
                 case.noise_rho*noise + case.noise_sd_radps*sqrt(1-case.noise_rho**2)*draw)
        bias = radians(.3 + case.drift_degps_per_s*max(0., t-2.))
        measured_delta = delta if t < 2. else case.steering_gain*delta+case.steering_zero_rad
        v = Signal(speed, True, t)
        raw = M2InputFrame(FrameId("robustness", 0, i), t, settings.ekf.coordinate_contract,
                           GateSample(t, Signal(stopped, True, t), v,
                                      Signal(float(x[1]+bias+noise), True, t), (v,)*4),
                           Signal(0., True, t), Signal(float(speed*x[1]), True, t))
        ego = EgoSample(raw, Signal(measured_delta*p.steering_ratio, True, t), 0)
        yield ego, (float(x[0]), atan2(float(x[0]), speed), bias)


def distribution(values):
    values = np.asarray(values, dtype=float)
    if not values.size:
        return dict(n=0, mean=None, p50=None, p95=None, p99=None, max=None)
    return dict(n=int(values.size), mean=float(np.mean(values)),
                **dict(zip(("p50", "p95", "p99", "max"), map(float, np.percentile(values, [50, 95, 99, 100])))))


def lag1(values):
    if len(values) < 3 or np.std(values[:-1]) == 0 or np.std(values[1:]) == 0:
        return None
    return float(np.corrcoef(values[:-1], values[1:])[0, 1])


def evaluate(case, *, samples, seed, warmup_s=2., false_valid_degps=.1):
    runner = PipelineRunner(settings_for(case))
    count, health = Counter(), Counter()
    errors = {name: [] for name in ("vy", "beta_deg", "bias_degps")}
    nis_all, nis_accepted, normalized_innovation, bias_nees, bias_sd, wall = ([] for _ in range(6))
    first_valid = None
    for ego, truth in experiment_stream(case, samples=samples, seed=seed):
        outcome = runner.step(ego)
        result = outcome.estimate
        wall.append(outcome.elapsed_ms)
        count["samples"] += 1
        count["overruns_10ms"] += outcome.elapsed_ms > 10.
        health[result.health.value if result else "awaiting_seed"] += 1
        if outcome.decision and result.feedback.r.action is FeedbackAction.ESTIMATE:
            count["feedback_approved"] += outcome.decision.r is FeedbackReason.STAGED
            count["feedback_rejected"] += outcome.decision.r is not FeedbackReason.STAGED
        if result and result.lateral_valid and result.yaw_bias_valid and first_valid is None:
            first_valid = ego.raw.t
        if ego.raw.t < warmup_s:
            continue
        count["post_warmup"] += 1
        valid = result is not None and result.yaw_bias_valid
        lateral = result is not None and result.lateral_valid
        count["valid_bias"] += valid
        count["valid_lateral"] += lateral
        if result and result.nis is not None:
            nis_all.append(result.nis)
            normalized_innovation.append(result.innovation/sqrt(result.innovation_variance))
            count["innovation_attempts"] += 1
            count["innovation_rejected"] += not result.yaw_update_used
            if result.yaw_update_used:
                nis_accepted.append(result.nis)
        if lateral:
            errors["vy"].append(result.vy_mps-truth[0])
            errors["beta_deg"].append(degrees(result.sideslip_rad-truth[1]))
        if valid:
            error = degrees(result.total_yaw_bias_radps-truth[2])
            errors["bias_degps"].append(error)
            count["false_valid_bias"] += abs(error) > false_valid_degps
            bias_nees.append(radians(error)**2/result.covariance[2][2])
            bias_sd.append(degrees(sqrt(result.covariance[2][2])))
    counts = dict(count)
    denominator, valid = count["post_warmup"], count["valid_bias"]
    counts.update(invalid_bias=denominator-valid, invalid_lateral=denominator-count["valid_lateral"],
                  false_valid_bias=count["false_valid_bias"], feedback_approved=count["feedback_approved"],
                  feedback_rejected=count["feedback_rejected"])
    metrics = {name: dict(n=len(e), mae=float(np.mean(np.abs(e))) if e else None,
                         rmse=sqrt(float(np.mean(np.square(e)))) if e else None,
                         absolute_error=distribution(np.abs(e))) for name, e in errors.items()}
    return dict(case=case.name, seed=seed, counts=counts, health=dict(health), first_valid_s=first_valid,
                availability=valid/denominator if denominator else None,
                false_valid_fraction_valid=count["false_valid_bias"]/valid if valid else None,
                false_valid_fraction_all=count["false_valid_bias"]/denominator if denominator else None,
                no_post_warmup_convergence=valid == 0, metrics=metrics, nis_all=distribution(nis_all),
                nis_accepted=distribution(nis_accepted), innovation_adjacent_attempt_lag1=lag1(normalized_innovation),
                bias_nees=distribution(bias_nees), reported_bias_sd_degps=distribution(bias_sd),
                latency_ms=distribution(wall))


def summarize_trials(trials):
    if not trials:
        raise ValueError("at least one independent trial required")
    totals = Counter()
    for trial in trials:
        totals.update(trial["counts"])
    valid = totals["valid_bias"]
    pooled = {}
    for name in ("vy", "beta_deg", "bias_degps"):
        terms = [t["metrics"][name] for t in trials if t["metrics"][name]["n"]]
        n = sum(term["n"] for term in terms)
        pooled[name] = dict(n=n, mae=sum(t["n"]*t["mae"] for t in terms)/n if n else None,
                            rmse=sqrt(sum(t["n"]*t["rmse"]**2 for t in terms)/n) if n else None)
    return dict(trials=len(trials), counts=dict(totals),
                no_convergence_trials=sum(t["no_post_warmup_convergence"] for t in trials),
                ever_false_valid_trials=sum(t["counts"]["false_valid_bias"] > 0 for t in trials),
                availability=valid/totals["post_warmup"],
                false_valid_fraction_valid=totals["false_valid_bias"]/valid if valid else None,
                false_valid_fraction_all=totals["false_valid_bias"]/totals["post_warmup"],
                pooled_valid_errors=pooled,
                trial_vy_rmse=distribution([t["metrics"]["vy"]["rmse"] for t in trials
                                            if t["metrics"]["vy"]["rmse"] is not None]),
                trial_bias_rmse=distribution([t["metrics"]["bias_degps"]["rmse"] for t in trials
                                              if t["metrics"]["bias_degps"]["rmse"] is not None]),
                trial_beta_rmse=distribution([t["metrics"]["beta_deg"]["rmse"] for t in trials
                                              if t["metrics"]["beta_deg"]["rmse"] is not None]),
                trial_nis_mean=distribution([t["nis_all"]["mean"] for t in trials if t["nis_all"]["mean"] is not None]))


def profile_loop(*, repeats, samples):
    """Sequential repeated workload rotations; retain every run and outlier.

    Prebuilt immutable ego samples exclude plant/scoring. A separate cProfile
    pass attributes aggregate costs and is never mixed with latency numbers.
    """
    workloads = ("moving_startup", "sine_steer", "dropout_stale", "global_reset", "high_noise")
    prepared = {name: [item.ego for item in synthetic_stream(name, samples=samples, seed=71)] for name in workloads}
    warmup = PipelineRunner(synthetic_settings("moving_startup"))
    for ego in prepared["moving_startup"][:200]:
        warmup.step(ego)
    records = []
    active = {"collections": 0}
    def gc_event(phase, info):
        if phase == "stop":
            active["collections"] += 1
    gc.callbacks.append(gc_event)
    try:
        for repeat in range(repeats):
            for offset in range(len(workloads)):
                name = workloads[(repeat+offset) % len(workloads)]
                runner = PipelineRunner(synthetic_settings(name))
                wall, cpu, gc_counts, events = [], [], [], []
                for i, ego in enumerate(prepared[name]):
                    active["collections"] = 0
                    cpu_start = thread_time_ns()
                    start = perf_counter_ns()
                    outcome = runner.step(ego)
                    wall_ms = (perf_counter_ns()-start)/1e6
                    cpu_ms = (thread_time_ns()-cpu_start)/1e6
                    wall.append(wall_ms)
                    cpu.append(cpu_ms)
                    gc_counts.append(active["collections"])
                    if wall_ms > 10.:
                        events.append(dict(cycle=i, wall_ms=wall_ms, thread_cpu_ms=cpu_ms,
                                           gc_collections=active["collections"], reset=outcome.reset,
                                           seeded=outcome.seed_consumed,
                                           health=outcome.estimate.health.value if outcome.estimate else "awaiting_seed",
                                           initializer=outcome.correction.initialization.state.value,
                                           yaw_update=outcome.estimate.yaw_update_used if outcome.estimate else False))
                records.append(dict(workload=name, repeat=repeat, wall_ms=distribution(wall),
                                    thread_cpu_ms=distribution(cpu), overrun_events=events,
                                    gc_collection_count=sum(gc_counts), wall_samples_ms=wall, cpu_samples_ms=cpu))
    finally:
        gc.callbacks.remove(gc_event)
    attribution = {}
    for name in workloads:
        runner = PipelineRunner(synthetic_settings(name))
        profiler = cProfile.Profile()
        profiler.enable()
        for ego in prepared[name]:
            runner.step(ego)
        profiler.disable()
        rows = []
        for (file, line, function), (primitive, total, own, cumulative, callers) in pstats.Stats(profiler).stats.items():
            rows.append(dict(file=file, line=line, function=function, calls=total,
                             own_s=own, cumulative_s=cumulative))
        attribution[name] = sorted(rows, key=lambda row: row["cumulative_s"], reverse=True)[:25]
    all_wall = [value for record in records for value in record["wall_samples_ms"]]
    return dict(repeats=repeats, samples_per_run=samples, warmup_samples=min(200, samples),
                gc_enabled=gc.isenabled(), methodology="rotating fixed workload order; GC callback active; "
                "wall/thread CPU timer pairs per cycle; independent cProfile pass; no affinity/pacing",
                wall_ms=distribution(all_wall), overruns=sum(len(r["overrun_events"]) for r in records),
                runs=records, attribution=attribution)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--trials", type=int, default=12)
    parser.add_argument("--samples", type=int, default=600)
    parser.add_argument("--base-seed", type=int, default=20261110)
    parser.add_argument("--case", action="append", help="optional exact case name, repeatable")
    parser.add_argument("--profile-repeats", type=int, default=5)
    parser.add_argument("--profile-samples", type=int, default=800)
    parser.add_argument("--skip-profile", action="store_true")
    args = parser.parse_args()
    if args.trials < 2 or args.samples < 400 or args.profile_repeats < 2 or args.profile_samples < 400:
        parser.error("need >=2 trials/repeats and >=400 samples")
    if args.output.exists():
        parser.error("output exists; select a fresh filename")
    selected = [c for c in cases() if args.case is None or c.name in args.case]
    if not selected or (args.case and set(args.case) != {c.name for c in selected}):
        parser.error("unknown/empty case selection")
    seeds = [args.base_seed+1009*i for i in range(args.trials)]
    result = dict(python=platform.python_version(), numpy=np.__version__, platform=platform.platform(),
                  processor=platform.processor(), clocks={name: vars(get_clock_info(name)) for name in ("perf_counter", "thread_time")},
                  seeds=seeds, samples_per_trial=args.samples, warmup_s=2., false_valid_target_degps=.1,
                  methodology="paired deterministic seeds across one-factor sensitivity cases plus compound fault; "
                  "truth only in offline scorer; valid-only errors with availability/nonconvergence denominators; "
                  "pre-gate NIS retained; not production calibration or a statistical integrity certificate",
                  source_sha256={name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in (
                      "vde/bias_removal.py", "vde/bias_feedback.py", "vde/state_estimator.py",
                      "benchmarks/m3_pipeline.py", "benchmarks/m3_robustness.py")}, cases=[])
    for index, case in enumerate(selected):
        trials = [evaluate(case, samples=args.samples, seed=seed) for seed in seeds]
        result["cases"].append(dict(specification=asdict(case), settings=settings_for(case).as_dict(),
                                    trials=trials, summary=summarize_trials(trials)))
        print(f"{index+1}/{len(selected)} {case.name}", flush=True)
    result["profiling"] = None if args.skip_profile else profile_loop(repeats=args.profile_repeats, samples=args.profile_samples)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(args.output)


if __name__ == "__main__":
    main()
