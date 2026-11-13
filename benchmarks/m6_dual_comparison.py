"""FR-C6 research comparison under a shared causal baseline M5 schedule.

python -m benchmarks.m6_dual_comparison --output .internal-reports/m6-5b-summary.json
Configuration is declared here before scoring; no reference feeds estimators.
"""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path
from time import perf_counter_ns

import numpy as np

from .dual_ekf import DualConfig, DualEKF
from .m3_end_to_end import synthetic_settings
from .m3_validation import plant_step
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayRunner
from .m6_demo import rls_settings
from .m6_integrated_simulation import (AY_BIAS, GYRO_BIAS, CorrectedYawDerivative, aligned_observation,
                                        calibrated_ay, plant_measurements, simulated_stream, steering)
from vde.bias_removal import Signal
from vde.parameter_rls import CorneringRLS


STEP_T = 8.0
CF_AFTER = 72000.0


def sensor_stream(case):
    if case not in ("clean_5a", "cf_step_10pct"):
        raise ValueError("unknown comparison case")
    nominal = synthetic_settings("straight").nominal
    x = np.zeros(2)
    for phase, sample, original_ref in simulated_stream():
        t = sample.raw.t
        current = replace(nominal, cf_n_per_rad=CF_AFTER) if case == "cf_step_10pct" and t >= STEP_T else nominal
        if case == "clean_5a":
            ref = original_ref
        else:
            previous = replace(nominal, cf_n_per_rad=CF_AFTER) if t-.01 >= STEP_T-1e-12 else nominal
            if t > 3.:
                x = plant_step(x, steering(t-.01), previous)
            ay, rdot = plant_measurements(x, steering(t), current)
            raw = replace(sample.raw, ego=replace(sample.raw.ego, r=Signal(float(x[1])+GYRO_BIAS, True, t)),
                          ay=Signal(ay+AY_BIAS, True, t),
                          ax=Signal(sample.raw.ax.value if t < 3. else -float(x[0]*x[1]), True, t))
            sample = replace(sample, raw=raw)
            ref = dict(vy=float(x[0]), r=float(x[1]), ay=ay, yaw_accel=rdot)
        yield phase, sample, dict(ref, ratios=[current.cf_n_per_rad/current.mass_kg,
                                               current.cr_n_per_rad/current.mass_kg])


def distribution(values):
    if not values:
        return None
    a = np.asarray(values, dtype=float)
    return dict(n=len(a), median_ms=float(np.median(a)), p95_ms=float(np.percentile(a, 95)),
                max_ms=float(np.max(a)), mean_ms=float(np.mean(a)))


def tracking_event(trace, method, band):
    start = None
    updates = 0
    for row in trace:
        if row["t"] < STEP_T:
            continue
        updates += int(row[method]["updated"])
        error = np.abs(np.array(row[method]["theta"])-row["reference_scoring_only"]["ratios"])/row["reference_scoring_only"]["ratios"]
        if max(error) > band:
            start = None
        elif start is None:
            start = row["t"]
        if start is not None and row["t"]-start >= 1.-1e-12 and updates:
            return dict(band=band, start_t=start, confirmed_t=row["t"], elapsed_since_step_s=row["t"]-STEP_T,
                        post_step_gate_open_s=row["post_step_gate_open_s"], post_step_updates=updates)
    return None


def compare_case(case, measure_time=False):
    settings = synthetic_settings("straight")
    temporal, richness = experimental_settings()
    runner = M5ReplayRunner(settings, temporal, richness, allow_test_ay_correction=True)
    rls = CorneringRLS(settings.nominal, rls_settings())
    dual = DualEKF(settings.nominal, rls_settings(), DualConfig())
    derivative = CorrectedYawDerivative()
    reasons = dict(rls=Counter(), dual=Counter())
    freeze = dict(rls=True, dual=True)
    timings = {name: [] for name in ("paired_rls_parameter", "paired_dual_parameter", "paired_rls_state_plus_parameter",
                                   "paired_dual_state_plus_parameter", "all_rls_parameter", "all_dual_state_plus_parameter")}
    baseline_probe = dict(last=None)
    profiled_m3 = None
    rows = []
    post_opens = 0
    for phase, sample, reference in sensor_stream(case):
        # Instrument only this benchmark instance. Wrapper calls the original
        # M3 update unchanged, excludes common M2/M5 and simulation/scoring.
        if measure_time and runner.pipeline.m3 is not None and runner.pipeline.m3 is not profiled_m3:
            original = runner.pipeline.m3.update

            def profiled_update(inp, original=original):
                start = perf_counter_ns()
                result = original(inp)
                baseline_probe["last"] = (perf_counter_ns()-start)/1e6
                return result

            runner.pipeline.m3.update = profiled_update
            profiled_m3 = runner.pipeline.m3
        baseline_probe["last"] = None
        outcome = runner.step(sample, corrected_ay=calibrated_ay(sample))
        mapped = outcome.m5
        target = derivative.update(mapped.frame, mapped.yaw_mode)
        observation, alignment = aligned_observation(mapped, target)
        before_rls, before_dual = rls.result(), dual.snapshot()
        start = perf_counter_ns() if measure_time else 0
        r = rls.update(mapped, observation)
        elapsed_rls = (perf_counter_ns()-start)/1e6 if measure_time else None
        d = dual.update(mapped, observation, measure_time)
        if measure_time:
            timings["all_rls_parameter"].append(elapsed_rls)
            if d["state_ms"] is not None:
                timings["all_dual_state_plus_parameter"].append(d["state_ms"]+d["parameter_ms"])
            if r.updated and d["updated"] and baseline_probe["last"] is not None:
                timings["paired_rls_parameter"].append(elapsed_rls)
                timings["paired_dual_parameter"].append(d["parameter_ms"])
                timings["paired_rls_state_plus_parameter"].append(baseline_probe["last"]+elapsed_rls)
                timings["paired_dual_state_plus_parameter"].append(d["state_ms"]+d["parameter_ms"])
        if not r.updated:
            freeze["rls"] &= r.theta == before_rls.theta and r.covariance == before_rls.covariance
        if not d["updated"]:
            freeze["dual"] &= d["theta"] == before_dual["theta"] and d["covariance"] == before_dual["covariance"]
        reasons["rls"][r.reason.value] += 1
        reasons["dual"][d["reason"]] += 1
        if sample.raw.t >= STEP_T:
            post_opens += int(mapped.decision.gate_open)
        rows.append(dict(t=sample.raw.t, phase=phase, gate_open=mapped.decision.gate_open,
                         gate_reason=mapped.decision.reason.value, observation_added=mapped.decision.observation_added,
                         post_step_gate_open_s=post_opens*.01, alignment=alignment,
                         baseline_state=(outcome.pipeline.estimate.vy_mps, outcome.pipeline.estimate.yaw_rate_radps)
                             if outcome.pipeline.estimate and outcome.pipeline.estimate.lateral_valid else None,
                         rls=asdict(r), dual={k:v for k,v in d.items() if k not in ("state_ms", "parameter_ms")},
                         reference_scoring_only=reference))
    summaries = {}
    for name in ("rls", "dual"):
        final = rows[-1][name]
        final_reference = rows[-1]["reference_scoring_only"]["ratios"]
        active = [row for row in rows if row["phase"] == "transient"]
        ratio_errors = [np.array(row[name]["theta"])-row["reference_scoring_only"]["ratios"] for row in active]
        states = [(row["baseline_state"] if name == "rls" else row["dual"]["state"], row["reference_scoring_only"])
                  for row in active if (row["baseline_state"] is not None if name == "rls" else row["dual"]["state_valid"])]
        state_errors = [[state[0]-ref["vy"], state[1]-ref["r"]] for state, ref in states]
        summaries[name] = dict(accepted_updates=final["update_count"], reasons=dict(reasons[name]),
            freeze_on_every_skip=freeze[name], final_theta=final["theta"], final_covariance=final["covariance"],
            final_relative_errors=(np.abs(np.array(final["theta"])-final_reference)/final_reference).tolist(),
            transient_ratio_rmse=np.sqrt(np.mean(np.array(ratio_errors)**2, axis=0)).tolist(),
            scored_transient_frames=len(active), valid_state_frames=len(states),
            state_rmse_vy_r=np.sqrt(np.mean(np.array(state_errors)**2, axis=0)).tolist() if states else None,
            post_step_accepted_updates=sum(row[name]["updated"] for row in rows if row["t"] >= STEP_T) if case != "clean_5a" else None,
            tracking_10pct=tracking_event(rows, name, .10) if case != "clean_5a" else None,
            tracking_1pct=tracking_event(rows, name, .01) if case != "clean_5a" else None)
        summaries[name]["first_update_t"] = next((row["t"] for row in rows if row[name]["updated"]), None)
        summaries[name]["last_update_t"] = next((row["t"] for row in reversed(rows) if row[name]["updated"]), None)
    rejected = [row for row in rows if row["gate_open"] and not row["dual"]["updated"]]
    paired = [row for row in rows if row["rls"]["updated"] and row["dual"]["updated"]]
    common_states = [row for row in rows if row["phase"] == "transient"
                     and row["baseline_state"] is not None and row["dual"]["state_valid"]]
    paired_errors = {name: np.sqrt(np.mean(np.array([
        np.array(row[name]["theta"])-row["reference_scoring_only"]["ratios"] for row in paired])**2, axis=0)).tolist()
        if paired else None for name in ("rls", "dual")}
    common_state_errors = {}
    for name in ("rls", "dual"):
        differences = []
        for row in common_states:
            state = row["baseline_state"] if name == "rls" else row["dual"]["state"]
            ref = row["reference_scoring_only"]
            differences.append([state[0]-ref["vy"], state[1]-ref["r"]])
        common_state_errors[name] = np.sqrt(np.mean(np.array(differences)**2, axis=0)).tolist() if differences else None
    return dict(case=case, settings=settings.as_dict(), total_frames=len(rows),
                gate_reasons=dict(Counter(row["gate_reason"] for row in rows)),
                shared_gate_open=sum(row["gate_open"] for row in rows), methods=summaries,
                dual_state_reasons=dict(Counter(row["dual"]["state_reason"] for row in rows)),
                first_dual_own_rejection=rejected[0] if rejected else None,
                paired_update_frames=len(paired), paired_ratio_rmse=paired_errors,
                common_valid_state_frames=len(common_states), common_state_rmse_vy_r=common_state_errors,
                desktop_times={name: distribution(v) for name,v in timings.items()}, trace=rows)


def run_comparison(timing_repeats=3):
    if type(timing_repeats) is not int or timing_repeats < 0:
        raise ValueError("timing_repeats must be a nonnegative integer")
    temporal, richness = experimental_settings()
    results = []
    for case in ("clean_5a", "cf_step_10pct"):
        result = compare_case(case)  # Untimed numerical reference/warm-up.
        timing_runs = [compare_case(case, True)["desktop_times"] for _ in range(timing_repeats)]
        result["desktop_timing_repeats"] = timing_runs
        results.append(result)
    return dict(schema_version="M6_5B_RLS_DUAL_EKF_COMPARISON_V1", label="CONTROLLED_INTEGRATED_SIMULATION_NOT_EV",
                dual_profile="DUAL_EKF_RESEARCH_V1", dual_config=asdict(DualConfig()),
                parameter_initialization_and_weights=asdict(rls_settings()),
                m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                challenge=dict(step_t=STEP_T, cf_before=80000., cf_after=CF_AFTER),
                timing_repeats=timing_repeats, scenarios=results)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--timing-repeats", type=int, default=3)
    args = parser.parse_args()
    result = run_comparison(args.timing_repeats)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps({s["case"]: {name: dict(updates=m["accepted_updates"], errors=m["final_relative_errors"])
                                  for name,m in s["methods"].items()} for s in result["scenarios"]}))


if __name__ == "__main__":
    main()
