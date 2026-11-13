"""5A actual M2 -> M3 -> M5 -> M6 on an integrated bicycle trajectory.

python -m benchmarks.m6_integrated_simulation --output .internal-reports/m6-5a-trace.json
No EKF state, validity or information timestamp is replaced by simulation truth.
"""

import argparse
from collections import Counter
from dataclasses import asdict, dataclass
from math import atan2, pi, radians, sin, cos
import json
from pathlib import Path

import numpy as np

from .m3_end_to_end import synthetic_settings
from .m3_pipeline import EgoSample
from .m3_validation import plant_step
from .m5_m10_replay import experimental_settings, Statistics
from .m5_replay_adapter import DeclaredLateralCorrection, M5ReplayRunner
from .m6_demo import rls_settings
from vde.bias_feedback import CorrectionMode, FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal, _finite_number
from vde.excitation_gate import Correction
from vde.parameter_rls import CorneringRLS, RegressionObservation


from vde.yaw_derivative import DerivativeResult, CorrectedYawDerivative, aligned_observation


DT = .01
AY_BIAS = .05  # Known simulated sensor calibration, m/s2; bank declared flat.
GYRO_BIAS = radians(.3)  # Only the sensor generator knows this value.


def steering(t):
    return .04*sin(2*pi*(t-5.))**2 if 5. <= t < 11. else 0.


def speed(t):
    if t <= 1.:
        return 0.
    if t < 3.:
        return 7.5*(1-cos(pi*(t-1.)/2.))
    return 15.


def plant_measurements(state, delta, nominal):
    """Same geometric-slip force/moment equations as the 1 ms midpoint plant."""
    vy, r = map(float, state)
    ff = nominal.cf_n_per_rad*(delta-atan2(vy+nominal.lf_m*r, 15.))
    fr = -nominal.cr_n_per_rad*atan2(vy-nominal.lr_m*r, 15.)
    return (ff+fr)/nominal.mass_kg, (nominal.lf_m*ff-nominal.lr_m*fr)/nominal.inertia_kgm2


def simulated_stream():
    settings = synthetic_settings("straight")
    p = settings.nominal
    state = np.zeros(2)
    for n in range(1501):
        t = round(n*DT, 8)
        # Lateral state is exactly zero during straight standstill/acceleration.
        # Steering begins after vx reaches 15 m/s, the existing plant's speed.
        if n and t > 3.:
            state = plant_step(state, steering(t-DT), p)
        delta, vx = steering(t), speed(t)
        ay, rdot = plant_measurements(state, delta, p)
        phase = ("standstill" if t <= 1. else "acceleration" if t < 3. else
                 "straight_before" if t < 5. else "transient" if t < 11. else "straight_after")
        v = Signal(vx, True, t)
        raw = M2InputFrame(FrameId("integrated-5a", 0, n), t, settings.ekf.coordinate_contract,
                           GateSample(t, Signal(vx == 0., True, t), v,
                                      Signal(float(state[1])+GYRO_BIAS, True, t), (v,)*4),
                           Signal((0. if t <= 1. or t >= 3. else 3.75*pi*sin(pi*(t-1.)/2.))
                                  -float(state[0]*state[1]), True, t),
                           Signal(ay+AY_BIAS, True, t))
        sample = EgoSample(raw, Signal(delta*p.steering_ratio, True, t), 0)
        # Reference bundle is only returned alongside samples for offline scoring.
        yield phase, sample, dict(vy=float(state[0]), r=float(state[1]), ay=ay, yaw_accel=rdot)


def calibrated_ay(sample):
    """Simulation-only calibrated packet; fixed known sensor affine conversion.

    Bank is declared zero in this flat-road simulation. The packet's original
    source time supports its calibration declaration, not the processing tick.
    Holding a raw packet never refreshes either timestamp. No reference input.
    """
    raw = sample.raw.ay
    corrected = Signal(raw.value-AY_BIAS if _finite_number(raw.value) else raw.value,
                       raw.valid, raw.source_t)
    return DeclaredLateralCorrection(sample.raw.frame_id, sample.m3_epoch, sample.raw.coordinate_contract,
                                     corrected, Correction(True, AY_BIAS, raw.source_t),
                                     "simulation:flat-bank-per-packet-known-ay-calibration")


def run_integrated():
    settings = synthetic_settings("straight")
    temporal, richness = experimental_settings()
    runner = M5ReplayRunner(settings, temporal, richness, allow_test_ay_correction=True)
    estimator = CorneringRLS(settings.nominal, rls_settings())
    derivative = CorrectedYawDerivative()
    initial = asdict(estimator.result())
    phases, rows = {}, []
    first_open = first_update = None
    derivative_errors = Statistics()
    for phase, sample, reference in simulated_stream():
        outcome = runner.step(sample, corrected_ay=calibrated_ay(sample))
        mapped = outcome.m5
        target = derivative.update(mapped.frame, mapped.yaw_mode)
        observation, alignment = aligned_observation(mapped, target)
        before = estimator.result()
        result = estimator.update(mapped, observation)
        frozen = result.theta == before.theta and result.covariance == before.covariance
        d, estimate = mapped.decision, outcome.pipeline.estimate
        if d.gate_open and first_open is None:
            first_open = sample.raw.t
        if result.updated and first_update is None:
            first_update = sample.raw.t
        derivative_errors.add(target.signal.value-reference["yaw_accel"] if target.signal is not None else None)
        if phase not in phases:
            phases[phase] = dict(start_t=sample.raw.t, before=asdict(before), cycles=0, m2_available=0,
                m2_modes=Counter(), m2_initialized=0,
                m3_health=Counter(), lateral_valid=0, yaw_bias_valid=0, vy_age=Statistics(),
                gate_reasons=Counter(), gate_open=0, observations_admitted=0, derivative_reasons=Counter(),
                alignment_reasons=Counter(), m6_reasons=Counter(), updates=0, exact_freeze_on_skips=True,
                representative_blockers={})
        stats = phases[phase]
        stats.update(end_t=sample.raw.t, after=asdict(result))
        stats["cycles"] += 1
        stats["m2_available"] += int(mapped.frame.r_corr.correction is not None)
        stats["m2_modes"][mapped.yaw_mode.value] += 1
        stats["m2_initialized"] += int(outcome.pipeline.correction.initialization.valid_yaw_bias)
        stats["m3_health"][estimate.health.value if estimate else "unavailable"] += 1
        stats["lateral_valid"] += int(estimate is not None and estimate.lateral_valid)
        stats["yaw_bias_valid"] += int(estimate is not None and estimate.yaw_bias_valid)
        stats["vy_age"].add(sample.raw.t-mapped.vy.signal.source_t if mapped.vy else None)
        stats["gate_reasons"][d.reason.value] += 1
        stats["gate_open"] += int(d.gate_open)
        stats["observations_admitted"] += int(d.observation_added)
        stats["derivative_reasons"][target.reason] += 1
        stats["alignment_reasons"][alignment] += 1
        stats["m6_reasons"][result.reason.value] += 1
        stats["updates"] += int(result.updated)
        stats["exact_freeze_on_skips"] &= result.updated or frozen
        if not result.updated:
            stats["representative_blockers"].setdefault(d.reason.value+"/"+result.reason.value,
                                                      dict(cycle=sample.raw.frame_id.cycle_id, t=sample.raw.t))
        rows.append(dict(phase=phase, t=sample.raw.t, frame_id=asdict(sample.raw.frame_id), m3_epoch=sample.m3_epoch,
            raw_signals=dict(v=asdict(sample.raw.ego.v), delta_sw=asdict(sample.steering_wheel_angle),
                             r=asdict(sample.raw.ego.r), ay=asdict(sample.raw.ay), ax=asdict(sample.raw.ax)),
            r_corr=asdict(mapped.frame.r_corr), ay_corr=asdict(mapped.frame.ay_corr),
            m2_yaw_mode=mapped.yaw_mode.value, m2_offset_version=outcome.pipeline.correction.r.offset_version,
            m2_source_packet=outcome.pipeline.correction.r.source_packet,
            m2_initialized=outcome.pipeline.correction.initialization.valid_yaw_bias,
            m3_health=estimate.health.value if estimate else None,
            m3_lateral_valid=estimate.lateral_valid if estimate else False,
            m3_yaw_bias_valid=estimate.yaw_bias_valid if estimate else False,
            m3_vy=estimate.vy_mps if estimate else None,
            m3_information_t=estimate.information_t if estimate else None,
            vy=asdict(mapped.vy) if mapped.vy else None, adapter_prerequisites=mapped.prerequisites,
            gate_open=d.gate_open, gate_reason=d.reason.value, observation_added=d.observation_added,
            observations=d.observations, strength=d.strength, singular_ratio=d.singular_ratio, variation=d.variation,
            yaw_derivative=asdict(target), alignment_reason=alignment,
            m6=asdict(result), exact_freeze_on_skip=not result.updated and frozen,
            reference_scoring_only=reference))
    for stats in phases.values():
        stats["vy_age"] = stats["vy_age"].result()
    return dict(schema_version="M6_5A_INTEGRATED_SIMULATION_V1", label="INTEGRATED_BICYCLE_SIMULATION_NOT_EV",
                settings=settings.as_dict(), m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                derivative_config=dict(max_support_s=.025, max_sample_age_s=.03, max_correction_age_s=.2,
                    max_offset_change_radps=.001, frame_step_s=DT, frame_time_tolerance_s=1e-9,
                    held_raw_roundoff_tolerance_radps=1e-12),
                rls_config=asdict(rls_settings()), calibration=dict(ay_bias=AY_BIAS, bank_rad=0.,
                    provenance="simulation:flat-bank-per-packet-known-ay-calibration"),
                initial=initial, final=asdict(estimator.result()), first_gate_open_t=first_open,
                first_update_t=first_update, phases=phases, derivative_error_scoring_only=derivative_errors.result(), trace=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = run_integrated()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    print(json.dumps(dict(output=str(args.output.resolve()), first_gate_open_t=result["first_gate_open_t"],
                         first_update_t=result["first_update_t"], updates=result["final"]["update_count"])))


if __name__ == "__main__":
    main()
