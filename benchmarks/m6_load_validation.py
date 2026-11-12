"""4C AC-07 regressor-consistent synthetic load controls; not EV validation.

python -m benchmarks.m6_load_validation --output .internal-reports/m6-4c-trace.json
"""

import argparse
from collections import Counter
from dataclasses import asdict
from fractions import Fraction
import json
from math import pi
from pathlib import Path

import numpy as np

from .m3_end_to_end import synthetic_settings
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayAdapter
from .m5_synthetic import declaration, synthetic_pair
from .m6_demo import demo_inputs, rls_settings
from .m6_validation import DT, STEP_CYCLE, STEP_TIME, PERSIST_S, _snapshot, sustained_event
from vde.bias_removal import Signal, _finite_number
from vde.excitation_richness import NominalGeometry, physical_design
from vde.parameter_rls import CorneringRLS, RegressionObservation


G0 = 9.80665  # Conventional standard gravity, m/s2, display conversion only.


def understeer_gradient(cf_ratio, cr_ratio, lf, lr):
    """PRD K_us in rad/(m/s2); rad treated dimensionless by the model."""
    if any(not _finite_number(x) or x <= 0 for x in (cf_ratio, cr_ratio, lf, lr)):
        raise ValueError("positive finite ratios and geometry required")
    return (lr/cf_ratio-lf/cr_ratio)/(lf+lr)


def to_deg_per_g(kus):
    return kus*G0*180/pi


def planted_load(post_event, matched=False):
    """Fixture/scorer only. Rational arithmetic preserves matched ratios exactly.

    Absolute Iz increases with mass so Iz/m stays fixed. These parameters
    NEVER replace nominal settings in either M5 or M6.
    """
    mass = Fraction(1950 if post_event else 1650)
    factor = mass/Fraction(1650) if matched else Fraction(1)
    cf, cr = Fraction(80000)*factor, Fraction(95000)*factor
    rho = Fraction(2700, 1650)
    return dict(mass_kg=float(mass), cf_n_per_rad=float(cf), cr_n_per_rad=float(cr),
                iz_kgm2=float(mass*rho), rho_m2=float(rho), lf_m=1.2, lr_m=1.5,
                ratios=(float(cf/mass), float(cr/mass)))


def _event(trace, predicate):
    # Reuse 4B persistence scorer; translate its Cf-step clock labels only.
    event = sustained_event((dict(r, post_step_gate_open_s=r["post_event_gate_open_s"]) for r in trace),
                            predicate, STEP_TIME, PERSIST_S)
    if event:
        event["elapsed_since_event_s"] = event.pop("elapsed_since_step_s")
        event["post_event_gate_open_s"] = event.pop("post_step_gate_open_s")
    return event


def load_scenario(matched=False):
    settings = synthetic_settings("sine_steer")
    nominal = settings.nominal
    geometry = NominalGeometry(nominal.lf_m, nominal.lr_m, nominal.inertia_kgm2/nominal.mass_kg)
    _, sample0, pipeline0, _, _, _ = next(demo_inputs())
    template = sample0, pipeline0
    adapter = M5ReplayAdapter(nominal, *experimental_settings(), allow_test_ay_correction=True)
    estimator = CorneringRLS(nominal, rls_settings())

    def snapshot(result):
        state = _snapshot(result)
        k = understeer_gradient(*result.theta, geometry.lf_m, geometry.lr_m)
        return dict(state, kus_rad_per_mps2=k, kus_deg_per_g=to_deg_per_g(k))

    initial = snapshot(estimator.result())
    phases, reasons, skips, trace = {}, Counter(), Counter(), []
    opens = post_opens = 0
    freeze = prerequisites = True
    for n in range(3000):
        phase = "post_event" if n >= STEP_CYCLE else "pre_event"
        planted = planted_load(n >= STEP_CYCLE, matched)  # Producer/scorer only.
        reference = np.array(planted["ratios"])
        sample, pipeline = synthetic_pair(n, settings, template)
        phi = physical_design(sample.raw.ego.v.value, pipeline.estimate.vy_mps,
                              sample.steering_wheel_angle.value/nominal.steering_ratio,
                              pipeline.correction.r.corrected_value, geometry)
        target = phi @ reference
        ay, yaw = Signal(float(target[0]), True, sample.raw.t), Signal(float(target[1]), True, sample.raw.t)
        mapped = adapter.update(sample, pipeline, corrected_ay=declaration(sample, ay))
        sources = tuple(getattr(mapped.frame, name).signal.source_t for name in
                        ("v", "delta_road", "r_corr", "ay_corr"))+(mapped.vy.signal.source_t,)
        observation = RegressionObservation(sample.raw.frame_id, sample.m3_epoch, sample.raw.t, sources, ay, yaw)
        before = estimator.result()
        result = estimator.update(mapped, observation)  # No event/mass/stiffness/reference argument.
        d = mapped.decision
        freeze &= result.updated or (result.theta == before.theta and result.covariance == before.covariance)
        prerequisites &= not mapped.prerequisites
        opens += int(d.gate_open)
        post_opens += int(d.gate_open and n >= STEP_CYCLE)
        reasons[d.reason.value] += 1
        skips[result.reason.value] += 1
        if phase not in phases:
            phases[phase] = dict(start_t=sample.raw.t, start_cycle=n, before=snapshot(before), updates=0,
                                 gate_open_frames=0, gate_reasons=Counter())
        stats = phases[phase]
        stats.update(end_t=sample.raw.t, end_cycle=n, after=snapshot(result))
        stats["updates"] += int(result.updated)
        stats["gate_open_frames"] += int(d.gate_open)
        stats["gate_reasons"][d.reason.value] += 1
        k_est = understeer_gradient(*result.theta, geometry.lf_m, geometry.lr_m)
        k_ref = understeer_gradient(*planted["ratios"], planted["lf_m"], planted["lr_m"])
        trace.append(dict(cycle=n, t=sample.raw.t, phase=phase, frame_id=asdict(sample.raw.frame_id),
                          m3_epoch=sample.m3_epoch, source_times=sources,
                          time_since_event_s=sample.raw.t-STEP_TIME if n >= STEP_CYCLE else None,
                          cumulative_gate_open_s=opens*DT, post_event_gate_open_s=post_opens*DT,
                          vx=sample.raw.ego.v.value, vy=mapped.vy.signal.value, delta_road=mapped.frame.delta_road.signal.value,
                          r_corr=mapped.frame.r_corr.signal.value, ay_corr=ay.value, yaw_accel=yaw.value,
                          prerequisites=mapped.prerequisites, gate_open=d.gate_open, gate_reason=d.reason.value,
                          observation_added=d.observation_added, m6=asdict(result), sigma_proxy=snapshot(result)["sigma_proxy"],
                          planted_scoring_only=planted,
                          relative_error_scoring_only=(np.abs(np.array(result.theta)-reference)/reference).tolist(),
                          kus=dict(estimate_rad_per_mps2=k_est, reference_rad_per_mps2=k_ref,
                                   estimate_deg_per_g=to_deg_per_g(k_est), reference_deg_per_g=to_deg_per_g(k_ref),
                                   signed_error_rad_per_mps2=k_est-k_ref,
                                   relative_error_scoring_only=abs(k_est-k_ref)/abs(k_ref))))
    joint = _event(trace, lambda row: max(row["relative_error_scoring_only"]) <= .10)
    per_ratio = {name: _event(trace, lambda row, i=i: row["relative_error_scoring_only"][i] <= .10)
                 for i, name in enumerate(("cf_m", "cr_m"))}
    pre, post = planted_load(False, matched), planted_load(True, matched)
    before_event, final = phases["post_event"]["before"], snapshot(estimator.result())
    expected_drop = np.array(pre["ratios"])-post["ratios"]
    actual_drop = np.array(before_event["theta"])-final["theta"]
    fraction = [float(actual_drop[i]/expected_drop[i]) if expected_drop[i] != 0 else None for i in range(2)]
    post_rows = trace[STEP_CYCLE:]
    summary = dict(total_frames=len(trace), event_t=STEP_TIME, persistence_s=PERSIST_S,
                   gate_open_frames=opens, accepted_updates=estimator.result().update_count,
                   first_gate_open_t=next((r["t"] for r in trace if r["gate_open"]), None),
                   cumulative_gate_open_s=opens*DT, post_event_gate_open_s=post_opens*DT,
                   gate_reasons=dict(reasons), m6_reasons=dict(skips),
                   initial=initial, final=final, phases=phases, planted_pre_scoring_only=pre,
                   planted_post_scoring_only=post, joint_10pct_event=joint, ratio_10pct_events=per_ratio,
                   reference_ratio_drops=expected_drop.tolist(), actual_ratio_drops=actual_drop.tolist(),
                   fractions_of_ratio_drop_tracked=fraction,
                   final_relative_errors=trace[-1]["relative_error_scoring_only"],
                   post_confirmation_violations=(sum(max(r["relative_error_scoring_only"]) > .10
                       for r in trace if joint and r["t"] > joint["confirmed_t"]) if joint else None),
                   prerequisites_always_available=prerequisites, exact_freeze_on_every_skip=freeze,
                   kus_final=trace[-1]["kus"],
                   kus_acceptance=dict(status="unresolved", online_tolerance=None,
                                       note="PRD nominal/offline <=10% is not adopted for online K_us"),
                   max_post_event_relative_ratio_errors=np.max([r["relative_error_scoring_only"] for r in post_rows], axis=0).tolist())
    summary["criteria"] = dict(ratio_10pct_persistent=joint is not None,
        ratios_each_converge_within_10s_gate_open=all(e is not None and e["post_event_gate_open_s"] <= 10 for e in per_ratio.values()),
        final_ratio_errors_within_10pct=max(summary["final_relative_errors"]) <= .10,
        state_continuity=phases["post_event"]["before"] == phases["pre_event"]["after"],
        prerequisites_available=prerequisites)
    if matched:
        summary["criteria"].update(reference_ratios_constant=pre["ratios"] == post["ratios"],
            reference_kus_constant=trace[0]["kus"]["reference_rad_per_mps2"] == trace[-1]["kus"]["reference_rad_per_mps2"])
        summary["matched_max_estimate_deviation_from_initial"] = np.max(
            np.abs(np.array([r["m6"]["theta"] for r in trace])-initial["theta"]), axis=0).tolist()
    return dict(scenario="matched_ratio_control" if matched else "fixed_stiffness_load", summary=summary, trace=trace)


def run_load_validation():
    temporal, richness = experimental_settings()
    return dict(schema_version="M6_4C_SYNTHETIC_LOAD_VALIDATION_V1",
                label="REGRESSOR_CONSISTENT_SYNTHETIC_NOT_PLANT_NOT_EV",
                dt_s=DT, m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                rls_config=asdict(rls_settings()), kus_units="rad/(m/s2)", g0_mps2=G0,
                scenarios=[load_scenario(), load_scenario(matched=True)])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_load_validation()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps(dict(output=str(args.output.resolve()),
                         criteria={s["scenario"]: s["summary"]["criteria"] for s in result["scenarios"]})))


if __name__ == "__main__":
    main()
