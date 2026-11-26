"""4B synthetic AC-05/AC-06 validation, unchanged 4A gate/RLS settings.

python -m benchmarks.m6_validation --output .internal-reports/m6-4b-trace.json
Regressor-consistent typed controls, NOT an integrated plant or EV trajectory.
"""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np

from .m3_end_to_end import synthetic_settings
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayAdapter
from .m5_synthetic import declaration, synthetic_pair
from .m6_demo import demo_inputs, rls_settings
from vde.bias_removal import Signal
from vde.excitation_richness import NominalGeometry, physical_design
from vde.parameter_rls import CorneringRLS, RegressionObservation


DT = .01
STEP_CYCLE = 1000
STEP_TIME = STEP_CYCLE*DT
PERSIST_S = 1.0


def sustained_event(rows, predicate, start_time, persistence_s=PERSIST_S):
    """Offline scoring only: contiguous accepted/open frames, inclusive span.

    Both a confirmation timestamp and cumulative gate-open exposure are kept.
    One crossing cannot qualify. Gate exposure uses open-frame count * 10 ms.
    """
    start = previous = None
    for row in rows:
        if row["t"] < start_time:
            continue
        eligible = row["gate_open"] and row["m6"]["updated"] and predicate(row)
        if not eligible:
            start = previous = None
            continue
        if previous is None or abs(row["t"]-previous-DT) > 1e-6:
            start = row["t"]
        previous = row["t"]
        if row["t"]-start+1e-12 >= persistence_s:
            return dict(band_start_t=start, confirmed_t=row["t"],
                        elapsed_since_step_s=row["t"]-start_time,
                        cumulative_gate_open_s=row["cumulative_gate_open_s"],
                        post_step_gate_open_s=row["post_step_gate_open_s"])
    return None


def _snapshot(result):
    return dict(theta=result.theta, covariance=result.covariance,
                sigma_proxy=tuple(float(x) for x in np.sqrt(np.diag(result.covariance))),
                update_count=result.update_count)


def scenario(kind):
    if kind not in ("straight_freeze", "cf_step"):
        raise ValueError("only AC-05 and AC-06 are in scope")
    settings = synthetic_settings("sine_steer")
    nominal = settings.nominal
    geometry = NominalGeometry(nominal.lf_m, nominal.lr_m, nominal.inertia_kgm2/nominal.mass_kg)
    _, template_sample, template_out, _, _, _ = next(demo_inputs())
    template = template_sample, template_out
    adapter = M5ReplayAdapter(nominal, *experimental_settings(), allow_test_ay_correction=True)
    estimator = CorneringRLS(nominal, rls_settings())  # ONE instance across the Cf step.
    initial = _snapshot(estimator.result())
    trace, gate_reasons, m6_reasons = [], Counter(), Counter()
    phases = {}
    opens = post_opens = 0
    exact_freeze = all_prerequisites = True
    n_frames = 6001 if kind == "straight_freeze" else 3000
    for n in range(n_frames):
        phase = "straight" if kind == "straight_freeze" else "pre_step" if n < STEP_CYCLE else "post_step"
        sample, pipeline = synthetic_pair(n, settings, template)
        if kind == "straight_freeze":
            raw_yaw = Signal(.003, True, sample.raw.t)
            sample = replace(sample, steering_wheel_angle=Signal(0., True, sample.raw.t),
                             raw=replace(sample.raw, ego=replace(sample.raw.ego, r=raw_yaw)))
            pipeline = replace(pipeline, correction=replace(pipeline.correction,
                               r=replace(pipeline.correction.r, raw=raw_yaw, corrected_value=0.)),
                               estimate=replace(pipeline.estimate, vy_mps=0.))
        # Schedule and planted parameters belong to fixture/scorer ONLY.
        cf = 72000. if kind == "cf_step" and n >= STEP_CYCLE else 80000.
        reference = np.array([cf/nominal.mass_kg, nominal.cr_n_per_rad/nominal.mass_kg])
        phi = physical_design(sample.raw.ego.v.value, pipeline.estimate.vy_mps,
                              sample.steering_wheel_angle.value/nominal.steering_ratio,
                              pipeline.correction.r.corrected_value, geometry)
        target = phi @ reference
        ay = Signal(float(target[0]), True, sample.raw.t)
        yaw_accel = Signal(float(target[1]), True, sample.raw.t)
        mapped = adapter.update(sample, pipeline, corrected_ay=declaration(sample, ay))
        sources = tuple(getattr(mapped.frame, key).signal.source_t for key in
                        ("v", "delta_road", "r_corr", "ay_corr"))+(mapped.vy.signal.source_t,)
        observation = RegressionObservation(sample.raw.frame_id, sample.m3_epoch, sample.raw.t,
                                             sources, ay, yaw_accel)
        before = estimator.result()
        result = estimator.update(mapped, observation)
        frozen = result.theta == before.theta and result.covariance == before.covariance
        exact_freeze &= result.updated or frozen
        all_prerequisites &= not mapped.prerequisites
        d = mapped.decision
        opens += int(d.gate_open)
        if phase == "post_step":
            post_opens += int(d.gate_open)
        gate_reasons[d.reason.value] += 1
        m6_reasons[result.reason.value] += 1
        if phase not in phases:
            phases[phase] = dict(start_cycle=n, start_t=sample.raw.t, before=_snapshot(before),
                                 gate_open=0, updates=0, gate_reasons=Counter())
        stats = phases[phase]
        stats.update(end_cycle=n, end_t=sample.raw.t, after=_snapshot(result))
        stats["gate_open"] += int(d.gate_open)
        stats["updates"] += int(result.updated)
        stats["gate_reasons"][d.reason.value] += 1
        relative = np.abs(np.array(result.theta)-reference)/reference
        trace.append(dict(cycle=n, t=sample.raw.t, phase=phase,
                          time_since_step_s=sample.raw.t-STEP_TIME if phase == "post_step" else None,
                          frame_id=asdict(sample.raw.frame_id), m3_epoch=sample.m3_epoch,
                          source_times=sources, vx=sample.raw.ego.v.value,
                          delta_road=mapped.frame.delta_road.signal.value, r_corr=mapped.frame.r_corr.signal.value,
                          vy=mapped.vy.signal.value, ay_corr=ay.value, yaw_accel=yaw_accel.value,
                          prerequisites=mapped.prerequisites, gate_open=d.gate_open, gate_reason=d.reason.value,
                          observation_added=d.observation_added, m6=asdict(result),
                          sigma_proxy=_snapshot(result)["sigma_proxy"], frozen_on_skip=not result.updated and frozen,
                          cumulative_gate_open_s=opens*DT, post_step_gate_open_s=post_opens*DT,
                          reference_scoring_only=reference.tolist(), relative_error_scoring_only=relative.tolist()))
    summary = dict(total_frames=n_frames, span_s=trace[-1]["t"]-trace[0]["t"],
                   first_gate_open_t=next((r["t"] for r in trace if r["gate_open"]), None),
                   gate_open_frames=opens, cumulative_gate_open_s=opens*DT,
                   accepted_updates=estimator.result().update_count,
                   gate_reasons=dict(gate_reasons), m6_reasons=dict(m6_reasons),
                   initial=initial, final=_snapshot(estimator.result()), phases=phases,
                   all_corrections_and_prerequisites_available=all_prerequisites,
                   exact_freeze_on_every_skip=exact_freeze)
    if kind == "straight_freeze":
        summary["criteria"] = dict(span_at_least_60_s=summary["span_s"] >= 60.,
            zero_final_gate_openings=opens == 0, zero_rls_updates=summary["accepted_updates"] == 0,
            theta_exactly_unchanged=initial["theta"] == summary["final"]["theta"],
            covariance_exactly_unchanged=initial["covariance"] == summary["final"]["covariance"],
            prerequisites_available=all_prerequisites, speed_above_entry=all(r["vx"] > 8. for r in trace))
    else:
        ratio_event = sustained_event(trace, lambda r: max(r["relative_error_scoring_only"]) <= .10, STEP_TIME)
        strict_event = sustained_event(trace, lambda r: max(r["relative_error_scoring_only"]) <= .01, STEP_TIME)
        before_step = phases["post_step"]["before"]
        actual_drop = before_step["theta"][0]-summary["final"]["theta"][0]
        expected_drop = 8000./nominal.mass_kg
        mean_sigma_pre = np.mean([r["sigma_proxy"] for r in trace if 9. <= r["t"] < 10.], axis=0)
        mean_sigma_post = np.mean([r["sigma_proxy"] for r in trace if 29. <= r["t"] < 30.], axis=0)
        summary["tracking"] = dict(step_t=STEP_TIME, persistence_s=PERSIST_S, ratio_10pct_event=ratio_event,
            ratio_1pct_event_diagnostic=strict_event, actual_cf_ratio_drop=actual_drop,
            reference_cf_ratio_drop=expected_drop, fraction_of_drop_tracked=actual_drop/expected_drop,
            final_relative_errors=trace[-1]["relative_error_scoring_only"],
            max_post_step_cr_relative_error=max(r["relative_error_scoring_only"][1] for r in trace[STEP_CYCLE:]),
            sigma_proxy_mean_pre_last_1s=mean_sigma_pre.tolist(), sigma_proxy_mean_post_last_1s=mean_sigma_post.tolist(),
            ratio_10pct_violations_after_confirmation=(sum(max(r["relative_error_scoring_only"]) > .10
                for r in trace if ratio_event and r["t"] > ratio_event["confirmed_t"]) if ratio_event else None))
        summary["criteria"] = dict(fresh_updates_after_step=phases["post_step"]["updates"] > 0,
            sustained_ratio_error_at_most_10pct=ratio_event is not None,
            convergence_within_10s_gate_open=ratio_event is not None and ratio_event["post_step_gate_open_s"] <= 10.,
            final_ratio_errors_at_most_10pct=max(trace[-1]["relative_error_scoring_only"]) <= .10,
            at_least_90pct_of_cf_change_tracked=actual_drop >= .9*expected_drop,
            cr_always_within_10pct_after_step=summary["tracking"]["max_post_step_cr_relative_error"] <= .10,
            sigma_proxy_point_both_fall_after_step=all(a < b for a, b in zip(
                summary["final"]["sigma_proxy"], before_step["sigma_proxy"])),
            sigma_proxy_mean_both_fall_after_step=bool(np.all(mean_sigma_post < mean_sigma_pre)))
    return dict(scenario=kind, summary=summary, trace=trace)


def run_validation():
    temporal, richness = experimental_settings()
    return dict(schema_version="M6_4B_SYNTHETIC_VALIDATION_V1",
                label="REGRESSOR_CONSISTENT_SYNTHETIC_NOT_INTEGRATED_PLANT_NOT_EV",
                dt_s=DT, nominal=asdict(synthetic_settings("sine_steer").nominal),
                m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                rls_config=asdict(rls_settings()), scenarios=[scenario("straight_freeze"), scenario("cf_step")])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_validation()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps(dict(output=str(args.output.resolve()),
                         criteria={s["scenario"]:s["summary"]["criteria"] for s in result["scenarios"]})))


if __name__ == "__main__":
    main()
