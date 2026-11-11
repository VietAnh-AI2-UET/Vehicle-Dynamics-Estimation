"""Explicit validation-only noise profiles and availability/integrity scoring.

Metadata sets R, never truth-based fitting. Reference support/error categories
are computed AFTER runtime execution. Baseline and operating limits remain.
"""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from math import atan2, degrees, isfinite, pi, radians, sqrt
from pathlib import Path

from .m10_v0_replay import DEFAULT_HANDOFF, RUNS, common_circle_scores, read_contract, replay, settings_for_run
from .m3_pipeline import EgoSample, PipelineRunner, ReferenceSample
from .m3_robustness import Case, advance_plant, distribution, experiment_stream, plant_derivative, settings_for
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal


def declared_noise_profile(run_dir):
    read_contract(run_dir)  # Reject incompatible units/timing/conventions.
    meta = json.loads((Path(run_dir)/"meta.json").read_text(encoding="utf-8"))
    gyro = meta["signals"]["Yaw rate, raw"]
    sigma, quantum = gyro["noise_sigma"], gyro["quantum"]
    if (not isinstance(sigma, (int, float)) or isinstance(sigma, bool) or not isfinite(sigma) or sigma <= 0
            or not isinstance(quantum, (int, float)) or isinstance(quantum, bool)
            or not isfinite(quantum) or quantum < 0):
        raise ValueError("explicit finite v0 noise SD and quantization step required")
    gaussian = (sigma*pi/180)**2
    quantization = (quantum*pi/180)**2/12
    return dict(name="M10_V0_DECLARED_GYRO_R_VALIDATION_ONLY", source="meta.json/signals/Yaw rate, raw",
                sigma_degps=sigma, quantum_degps=quantum, gaussian_variance_radps2=gaussian,
                quantization_variance_radps2=quantization, yaw_variance=gaussian+quantization,
                assumption="declared white Gaussian variance plus small uniform independent quantization approximation; "
                           "not production calibration, not adaptive R, no truth/error fitting")


def apply_profile(settings, profile, *, declared):
    return replace(settings, ekf=replace(settings.ekf, yaw_variance=profile["yaw_variance"])) if declared else settings


def reference_support(row, settings):
    """SCORING ONLY: reference-supported moving subset, never a runtime gate."""
    c, p = settings.ekf, settings.nominal
    vx, vy, r, delta = (float(row[n]) for n in ("vx_ref", "vy_ref", "r_ref", "delta_ref"))
    ay = float(row["ay_ref"])
    if not all(isfinite(v) for v in (vx, vy, r, delta, ay)):
        raise ValueError("nonfinite reference domain input")
    speed = c.min_speed_mps <= vx <= c.max_speed_mps
    high_ay = abs(ay) > c.max_lateral_accel_mps2
    if not speed:
        return False, "low_or_outside_speed"
    if high_ay:
        return False, "high_ay"
    af, ar = delta-atan2(vy+p.lf_m*r, vx), -atan2(vy-p.lr_m*r, vx)
    supported = (abs(delta) <= c.max_road_steer_rad and abs(atan2(vy, vx)) <= c.max_sideslip_rad
                 and max(abs(af), abs(ar)) <= c.max_tire_slip_rad)
    return supported, "supported" if supported else "other_reference_envelope"


def metric_errors(errors):
    return {name: dict(n=len(values), rmse=sqrt(sum(v*v for v in values)/len(values)) if values else None,
                       mean_error=sum(values)/len(values) if values else None,
                       max_abs_error=max(map(abs, values)) if values else None) for name, values in errors.items()}


def assess(trace, truth_rows, settings):
    if len(trace) != len(truth_rows):
        raise ValueError("scoring trace length mismatch")
    count, errors = Counter(), {name: [] for name in ("vy_mps", "beta_deg", "bias_degps")}
    all_nis, accepted_nis = [], []
    recovery, support_intervals, active, prior_supported = [], [], None, False
    for (ref, result), row in zip(trace, truth_rows):
        if ref.t != float(row["t"]):
            raise ValueError("scoring timestamp mismatch")
        support, category = reference_support(row, settings)
        count[category] += 1
        valid = result is not None and result.lateral_valid
        bvalid = result is not None and result.yaw_bias_valid
        if support and not prior_supported:
            active = dict(start_t=ref.t, first_valid_t=None, start_kind="entry" if not support_intervals else "return")
            support_intervals.append(active)
        if not support and prior_supported:
            active["end_t"] = ref.t
        if support and valid and active["first_valid_t"] is None:
            active["first_valid_t"] = ref.t
            recovery.append(dict(start_t=active["start_t"], valid_t=ref.t, delay_s=ref.t-active["start_t"]))
        if support:
            count["valid_lateral_supported"] += valid
            count["valid_bias_supported"] += bvalid
            if valid:
                errors["vy_mps"].append(result.vy_mps-ref.vy_mps)
                errors["beta_deg"].append(degrees(result.sideslip_rad-ref.beta_rad))
            if bvalid:
                err = degrees(result.total_yaw_bias_radps-ref.yaw_bias_radps)
                errors["bias_degps"].append(err)
                count["false_valid_bias_supported"] += abs(err) > .1
            if result is not None and result.nis is not None:
                all_nis.append(result.nis)
                count["yaw_attempts_supported"] += 1
                count["yaw_accepted_supported"] += result.yaw_update_used
                count["yaw_rejected_supported"] += not result.yaw_update_used
                if result.yaw_update_used:
                    accepted_nis.append(result.nis)
            if result is not None and result.reason in ("state_outside_envelope", "posterior_outside_envelope"):
                count["premature_model_envelope_rejections"] += 1
        else:
            count["valid_lateral_outside_reference_support"] += valid
            if category == "high_ay":
                count["high_ay_invalid_lateral"] += not valid
        if bvalid:
            count["false_valid_bias_all"] += abs(degrees(result.total_yaw_bias_radps-ref.yaw_bias_radps)) > .1
        prior_supported = support
    if prior_supported:
        active["end_t"] = trace[-1][0].t
    count["invalid_lateral_supported"] = count["supported"]-count["valid_lateral_supported"]
    count["invalid_bias_supported"] = count["supported"]-count["valid_bias_supported"]
    for name in ("false_valid_bias_supported", "false_valid_bias_all", "high_ay", "high_ay_invalid_lateral",
                 "premature_model_envelope_rejections", "valid_lateral_outside_reference_support"):
        count[name] += 0
    return dict(counts=dict(count), supported_moving_validity=(count["valid_lateral_supported"]/count["supported"]
                                                             if count["supported"] else None),
                supported_bias_false_valid_fraction=(count["false_valid_bias_supported"]/count["valid_bias_supported"]
                                                     if count["valid_bias_supported"] else None),
                supported_valid_only_accuracy=metric_errors(errors), nis_supported_all=distribution(all_nis),
                nis_supported_accepted=distribution(accepted_nis), support_intervals=support_intervals,
                support_entry_recovery=recovery,
                domain_policy="post-runtime truth-only scoring mask using unchanged speed/ay/steer/slip/beta limits; "
                              "nominal geometry for slip evaluation; never sets runtime validity")


def negative_controls(profile, *, trials, samples, base_seed):
    sigma = profile["sigma_degps"]*pi/180
    specs = [Case("nominal_m10_noise", noise_sd_radps=sigma, moving_start=True),
             Case("cf_0.8", cf_factor=.8, noise_sd_radps=sigma, moving_start=True),
             Case("steer_zero_0.001", steering_zero_rad=.001, noise_sd_radps=sigma, moving_start=True),
             Case("drift_0.1", drift_degps_per_s=.1, noise_sd_radps=sigma, moving_start=True),
             Case("high_noise_0.002", noise_sd_radps=.002, moving_start=True),
             Case("out_of_profile_noise_0.01", noise_sd_radps=.01, moving_start=True)]
    outputs = []
    for case in specs:
        paired = {}
        for declared in (False, True):
            results = []
            for index in range(trials):
                seed = base_seed+1009*index
                settings = apply_profile(settings_for(case), profile, declared=declared)
                runner = PipelineRunner(settings)
                count, errors = Counter(), []
                for ego, truth in experiment_stream(case, samples=samples, seed=seed):
                    # Explicit synthetic quantization, not a modification of any M10 file.
                    q = profile["quantum_degps"]*pi/180
                    if q:
                        raw = ego.raw
                        r = replace(raw.ego.r, value=round(raw.ego.r.value/q)*q)
                        ego = replace(ego, raw=replace(raw, ego=replace(raw.ego, r=r)))
                    estimate = runner.step(ego).estimate
                    if ego.raw.t < 2.:
                        continue
                    count["opportunities"] += 1
                    valid = estimate is not None and estimate.yaw_bias_valid
                    count["valid"] += valid
                    if valid:
                        error = degrees(estimate.total_yaw_bias_radps-truth[2])
                        errors.append(error)
                        count["false_valid"] += abs(error) > .1
                count["invalid"] = count["opportunities"]-count["valid"]
                count["false_valid"] += 0
                results.append(dict(seed=seed, counts=dict(count),
                                    bias=metric_errors({"bias_degps": errors})["bias_degps"]))
            total = Counter()
            for trial in results:
                total.update(trial["counts"])
            paired["declared" if declared else "baseline"] = dict(trials=results, counts=dict(total),
                availability=total["valid"]/total["opportunities"],
                false_valid_fraction_valid=total["false_valid"]/total["valid"] if total["valid"] else None,
                false_valid_fraction_all=total["false_valid"]/total["opportunities"],
                pooled_valid_bias_rmse=(sqrt(sum(t["bias"]["n"]*t["bias"]["rmse"]**2 for t in results
                                                 if t["bias"]["n"])/total["valid"]) if total["valid"] else None),
                no_postwarmup_validity_trials=sum(t["counts"]["valid"] == 0 for t in results))
        outputs.append(dict(specification=asdict(case), profiles=paired))
        print("negative", case.name, flush=True)
    return dict(base_seed=base_seed, trials_per_case=trials, samples=samples, cases=outputs,
                note="paired independent synthetic moving-start fixtures, fixed prior, quantized ego gyro; "
                     "same profile R even in deliberate out-of-profile noise controls; GT only classifies errors")


def recovery_controls(profile, *, samples=600):
    """Independent controls: high-ay return, and startup spikes with/without
    an EXPLICIT coordinator reset. No GT-driven automatic recovery is added.
    """
    import numpy as np
    records = []
    for scenario in ("high_ay_return", "spikes_no_reset", "spikes_coordinator_reset"):
        for declared in (False, True):
            case = Case("recovery", maneuver="straight", moving_start=True)
            settings = apply_profile(settings_for(case), profile, declared=declared)
            runner = PipelineRunner(settings)
            x, delta_previous = np.zeros(2), 0.
            rng = np.random.default_rng(20261110)
            trace, truth, health, reasons = [], [], Counter(), Counter()
            for i in range(samples):
                t = round(i*.01, 8)
                if i:
                    x = advance_plant(x, 15., delta_previous, settings.nominal)
                delta = .08 if scenario == "high_ay_return" and 1. <= t < 3. else 0.
                delta_previous = delta
                bias = radians(.3)
                yaw = (float(x[1]+bias+rng.normal(0., profile["sigma_degps"]*pi/180))
                       if scenario == "high_ay_return" else radians(.6 if i == 0 else -.6 if i == 1 else .3))
                q = profile["quantum_degps"]*pi/180
                if q:
                    yaw = round(yaw/q)*q
                ay = float(plant_derivative(x, 15., delta, settings.nominal)[0]+15.*x[1])
                v = Signal(15., True, t)
                raw = M2InputFrame(FrameId("recovery-control", 0, i), t, settings.ekf.coordinate_contract,
                                   GateSample(t, Signal(False, True, t), v, Signal(yaw, True, t), (v,)*4),
                                   Signal(0., True, t), Signal(ay, True, t))
                epoch = 1 if scenario == "spikes_coordinator_reset" and i >= 100 else 0
                outcome = runner.step(EgoSample(raw, Signal(delta*settings.nominal.steering_ratio, True, t), epoch))
                result = outcome.estimate
                health[result.health.value] += 1
                reasons[result.reason] += 1
                ref = ReferenceSample(t, float(x[0]), atan2(float(x[0]), 15.), bias)
                trace.append((ref, result))
                truth.append(dict(t=t, vx_ref=15., vy_ref=float(x[0]), r_ref=float(x[1]), delta_ref=delta, ay_ref=ay))
            records.append(dict(scenario=scenario, profile="declared" if declared else "baseline",
                                settings=settings.as_dict(), health=dict(health), reasons=dict(reasons),
                                reset_cycle=100 if scenario == "spikes_coordinator_reset" else None,
                                assessment=assess(trace, truth, settings)))
    return dict(samples=samples, seed=20261110, runs=records,
                note="independent fixtures, not Member A runs. Spikes are predetermined +.6/-.6 deg/s then "
                     "healthy .3 deg/s. Reset is a predetermined external M3 epoch change at 1 s, never triggered by GT.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--handoff", type=Path, default=DEFAULT_HANDOFF)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--negative-trials", type=int, default=12)
    parser.add_argument("--negative-samples", type=int, default=600)
    args = parser.parse_args()
    if args.output.exists() or args.negative_trials < 2 or args.negative_samples < 400:
        parser.error("fresh output, >=2 trials and >=400 negative-control samples required")
    import csv
    result = dict(profile_policy="only gyro measurement variance changes; all Q/P, gates, limits and M2 unchanged",
                  source_sha256={name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in (
                      "benchmarks/m10_noise_availability.py", "benchmarks/m10_v0_replay.py",
                      "benchmarks/m3_pipeline.py", "benchmarks/m3_robustness.py",
                      "benchmarks/m3_end_to_end.py", "benchmarks/m3_validation.py",
                      "vde/bias_removal.py", "vde/bias_feedback.py", "vde/state_estimator.py")}, runs=[])
    last_profile = None
    for name in RUNS:
        directory = args.handoff/"out"/name
        profile = declared_noise_profile(directory)
        base = settings_for_run(directory)
        pair, traces = {}, {}
        for declared in (False, True):
            label = "declared" if declared else "baseline"
            settings = apply_profile(base, profile, declared=declared)
            summary, trace = replay(directory, settings_override=settings, return_scoring_trace=True)
            # Read only AFTER runtime; support truth is never passed to replay/filter.
            with (directory/"truth.csv").open(newline="", encoding="utf-8-sig") as stream:
                truth = list(csv.DictReader(stream))
            pair[label] = dict(replay=summary, availability=assess(trace, truth, settings))
            traces[label] = trace
            print(name, label, flush=True)
        common = common_circle_scores(traces["baseline"], traces["declared"])
        result["runs"].append(dict(run_id=name, declared_profile=profile, profiles=pair,
                                    common_valid_accuracy=dict(baseline=common["linear"], declared=common["pacejka"])))
        if last_profile is not None and last_profile != profile:
            raise ValueError("negative controls require one consistent declared noise profile")
        last_profile = profile
    result["negative_controls"] = negative_controls(last_profile, trials=args.negative_trials,
                                                    samples=args.negative_samples, base_seed=20261110)
    result["recovery_controls"] = recovery_controls(last_profile)
    integrity_failures = [case["specification"]["name"] for case in result["negative_controls"]["cases"]
                          if case["profiles"]["declared"]["counts"]["false_valid"]]
    result["checkpoint_decision"] = dict(
        git_review_ready=True, scope="human review of research baseline/offline validation; no commit, merge or deployment",
        original_default_unchanged=True, declared_profile_validation_only=True,
        runtime_recovery_change=False, bias_integrity_ready=not integrity_failures,
        promotion_blockers=integrity_failures,
        note="Reviewable experiment is not permission to silently promote noise R or claim trustworthy total bias. "
             "Automatic recovery needs a separately reviewed uncertainty/reinitialization contract.")
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
    print(args.output)


if __name__ == "__main__":
    main()
