"""Deterministic synthetic M5-to-M6 demo; not an M10/EV accuracy result.

python -m benchmarks.m6_demo --output .internal-reports/m6-demo-trace.json
"""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import json
from pathlib import Path

import numpy as np

from .m3_end_to_end import synthetic_settings, synthetic_stream
from .m3_pipeline import PipelineRunner
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayAdapter, M5ReplayOutcome
from .m5_synthetic import declaration, synthetic_pair
from vde.bias_removal import Signal
from vde.excitation_richness import NominalGeometry, physical_design
from vde.parameter_rls import CorneringRLS, RLSConfig, RegressionObservation
from vde.state_estimator import EKFHealth


def rls_settings():
    return RLSConfig(.99, ((400., 0.), (0., 400.)), (.04, .04),
                     (10., 10.), (100., 100.), 2., .03, .02)


def demo_inputs(planted=(40., 65.)):
    """Planted parameters used ONLY by producer and later offline scoring."""
    settings = synthetic_settings("sine_steer")
    runner = PipelineRunner(settings)
    template = None
    for item in synthetic_stream("sine_steer", samples=240):
        outcome = runner.step(item.ego)
        if outcome.estimate and outcome.estimate.health is EKFHealth.TRACKING and outcome.correction.r.selected:
            template = item.ego, outcome
    if template is None:
        raise ValueError("synthetic template unavailable")
    p = settings.nominal
    geometry = NominalGeometry(p.lf_m, p.lr_m, p.inertia_kgm2/p.mass_kg)
    for n in range(130):
        phase = "straight" if n < 10 else "transient" if n < 110 else "correction_loss"
        sample, outcome = synthetic_pair(n, settings, template)
        if phase == "straight":
            raw_yaw = Signal(.003, True, sample.raw.t)
            sample = replace(sample, steering_wheel_angle=Signal(0., True, sample.raw.t),
                             raw=replace(sample.raw, ego=replace(sample.raw.ego, r=raw_yaw)))
            outcome = replace(outcome, correction=replace(outcome.correction,
                              r=replace(outcome.correction.r, raw=raw_yaw, corrected_value=0.)),
                              estimate=replace(outcome.estimate, vy_mps=0.))
        phi = physical_design(sample.raw.ego.v.value, outcome.estimate.vy_mps,
                              sample.steering_wheel_angle.value/p.steering_ratio,
                              outcome.correction.r.corrected_value, geometry)
        targets = phi @ np.array(planted)
        ay = Signal(float(targets[0]), True, sample.raw.t)
        yaw_accel = Signal(float(targets[1]), True, sample.raw.t)
        corrected = declaration(sample, ay) if phase != "correction_loss" else None
        yield phase, sample, outcome, corrected, ay, yaw_accel


def authorized_sequence(planted=(40., 65.)):
    settings = synthetic_settings("sine_steer")
    adapter = M5ReplayAdapter(settings.nominal, *experimental_settings(), allow_test_ay_correction=True)
    for phase, sample, pipeline, corrected, ay, yaw_accel in demo_inputs(planted):
        outcome = M5ReplayOutcome(pipeline, adapter.update(sample, pipeline, corrected_ay=corrected))
        mapped = outcome.m5
        source_times = tuple(getattr(mapped.frame, name).signal.source_t
                             for name in ("v", "delta_road", "r_corr", "ay_corr"))+(mapped.vy.signal.source_t,)
        observation = RegressionObservation(sample.raw.frame_id, sample.m3_epoch, sample.raw.t,
                                             source_times, ay, yaw_accel)
        yield phase, outcome, observation


def run_demo():
    settings = synthetic_settings("sine_steer")
    config = rls_settings()
    planted = np.array([40., 65.])
    estimator = CorneringRLS(settings.nominal, config)
    initial = asdict(estimator.result())
    rows, phases = [], {}
    for phase, outcome, observation in authorized_sequence(tuple(planted)):
        before = estimator.result()
        result = estimator.update(outcome.m5, observation)
        d = outcome.m5.decision
        if phase not in phases:
            phases[phase] = dict(start_cycle=d.frame_id.cycle_id, before=asdict(before), updates=0,
                                 gate_open=0, m5_reasons=Counter(), m6_reasons=Counter(), frozen_on_every_skip=True)
        stats = phases[phase]
        stats["end_cycle"] = d.frame_id.cycle_id
        stats["after"] = asdict(result)
        stats["updates"] += int(result.updated)
        stats["gate_open"] += int(d.gate_open)
        stats["m5_reasons"][d.reason.value] += 1
        stats["m6_reasons"][result.reason.value] += 1
        if not result.updated:
            stats["frozen_on_every_skip"] &= (result.theta == before.theta and result.covariance == before.covariance)
        rows.append(dict(phase=phase, frame_id=asdict(d.frame_id), m3_epoch=d.m3_epoch, t=d.t,
                         source_times=observation.source_times,
                         ay_target=observation.ay_corr.value, yaw_accel_target=observation.yaw_accel.value,
                         m5_ay_corr=outcome.m5.frame.ay_corr.signal.value,
                         gate_open=d.gate_open, m5_reason=d.reason.value, observation_added=d.observation_added,
                         m6=asdict(result), error_l2_scoring_only=float(np.linalg.norm(np.array(result.theta)-planted))))
    temporal, richness = experimental_settings()
    return dict(schema_version="M6_M5_SYNTHETIC_DEMO_V1", label="SYNTHETIC_TYPED_UPSTREAM_NOT_EV_NOT_M10",
                planted_scoring_only=planted.tolist(), nominal=asdict(settings.nominal),
                rls_config=asdict(config), m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                initial=initial, final=asdict(estimator.result()), phases=phases,
                initial_error_l2=float(np.linalg.norm(np.array(initial["theta"])-planted)),
                final_error_l2=rows[-1]["error_l2_scoring_only"], trace=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_demo()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps(dict(output=str(args.output.resolve()), updates=result["final"]["update_count"],
                          initial_error=result["initial_error_l2"], final_error=result["final_error_l2"])))


if __name__ == "__main__":
    main()
