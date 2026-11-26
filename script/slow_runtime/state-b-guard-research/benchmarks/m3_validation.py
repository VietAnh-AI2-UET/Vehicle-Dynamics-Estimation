"""Deterministic M3 smoke validation and host timing, not an ECU benchmark.

Run: python -m benchmarks.m3_validation --output .internal-reports/<new>.json
All numeric settings are synthetic experiment choices, never calibrations.
Known plant state/bias is used only here for scoring, never in runtime input.
"""

import argparse
from collections import Counter
from dataclasses import asdict
import json
from math import atan2, degrees, radians, sin
from pathlib import Path
import platform
from time import perf_counter_ns

import numpy as np

from .m2_robustness import configurations
from vde.bias_feedback import (
    AxisLifecyclePolicy, BiasFeedbackIntegrator, FeedbackAction,
    FeedbackLifecyclePolicy, FeedbackPolicy, FrameId, M2InputFrame,
)
from vde.bias_removal import GateSample, Signal
from vde.state_estimator import (
    EKFConfig, EKFInput, ModelAssumptions, NominalVehicleParameters, VehicleStateEKF,
)


def experiment_settings():
    nominal = NominalVehicleParameters(1650., 2700., 1.2, 1.5, 80000., 95000., 16.)
    config = EKFConfig(
        coordinate_contract="test-specific-force-v1", period_s=.01,
        timestamp_tolerance_s=1e-9, control_max_age_s=.025, yaw_max_delay_s=0.,
        information_max_age_s=.05, min_speed_mps=3., max_speed_mps=35.,
        max_road_steer_rad=.10, max_tire_slip_rad=.12, max_sideslip_rad=.12,
        max_lateral_accel_mps2=4., initial_state=(0., 0., 0.),
        initial_covariance=((.25, 0., 0.), (0., .01, 0.), (0., 0., radians(.5)**2)),
        process_spectral_density=(.0025, 1e-6, 1e-10), yaw_variance=1e-8,
        innovation_nis_limit=25., min_yaw_updates=30, min_information_span_s=.29,
        variance_caps=(.1, .001, radians(.1)**2), max_abs_yaw_bias_radps=radians(1.),
        observability_scales=(1., .1, .01), observability_min_singular=1e-7,
        covariance_tolerance=1e-12,
    )
    policy = FeedbackPolicy(config.coordinate_contract, .01, 1e-9, radians(.05)**2,
                            radians(.2)**2, .04, .04, radians(1.), .5, 1.)
    axis = AxisLifecyclePolicy(.10, .10, .03, 1e-10, 1e-9, 1., 1)
    lifecycle = FeedbackLifecyclePolicy(axis, axis, axis, .20, .001, 1e-9, 5, 8)
    return nominal, config, policy, lifecycle


def plant_step(state, delta, p):
    """Independent midpoint plant at 1 ms, fixed ego vx=15 m/s."""
    def derivative(x):
        vy, r = x
        ff = p.cf_n_per_rad * (delta - atan2(vy + p.lf_m*r, 15.))
        fr = -p.cr_n_per_rad * atan2(vy - p.lr_m*r, 15.)
        return np.array([(ff+fr)/p.mass_kg-15.*r, (p.lf_m*ff-p.lr_m*fr)/p.inertia_kgm2])
    for _ in range(10):
        state = state + .001*derivative(state + .0005*derivative(state))
    return state


def run_case(name, bias_degps, source_hz, steering, *, samples, seed):
    p, c, policy, life = experiment_settings()
    initial = configurations()["base21"]
    wrapper = BiasFeedbackIntegrator(initial, policy, session_id="benchmark", sensor_epoch=0,
                                     m3_epoch=0, lifecycle=life)
    assumptions = ModelAssumptions(True, True, True, True, True)
    ekf = VehicleStateEKF(p, c, assumptions, session_id="benchmark", sensor_epoch=0, m3_epoch=0)
    rng = np.random.default_rng(seed)
    state = np.zeros(2)
    errors, latencies, health, modes = [], [], Counter(), Counter()
    first_valid = None
    feedback_rejections = updates = 0
    source_t = yaw = None
    for i in range(samples):
        t = round(i*.01, 8)
        if i:
            state = plant_step(state, steering((i-1)*.01), p)
        if i % (100//source_hz) == 0:
            source_t = t
            yaw = float(state[1] + radians(bias_degps) + rng.normal(0., 1e-4))
        speed = Signal(15., True, t)
        raw = M2InputFrame(FrameId("benchmark", 0, i), t, c.coordinate_contract,
                           GateSample(t, Signal(False, True, t), speed, Signal(yaw, True, source_t),
                                      (speed,)*4), None, None)
        corrected = wrapper.process(raw)
        inp = EKFInput(wrapper.prepare_m3_input(), speed, Signal(steering(t)*p.steering_ratio, True, t))
        start = perf_counter_ns()
        result = ekf.update(inp)
        latencies.append((perf_counter_ns()-start)/1e6)
        decision = wrapper.stage_feedback(result.feedback)
        feedback_rejections += (result.feedback.r.action is FeedbackAction.ESTIMATE
                                and decision.r.value != "staged")
        health[result.health.value] += 1
        modes[corrected.r.mode.value] += 1
        updates += result.yaw_update_used
        if result.lateral_valid and result.yaw_bias_valid:
            if first_valid is None:
                first_valid = t
            if t >= 2.:
                errors.append((result.vy_mps-state[0], degrees(result.sideslip_rad-atan2(state[0], 15.)),
                               degrees(result.total_yaw_bias_radps)-bias_degps))
    error_array = np.array(errors)
    return dict(name=name, seed=seed, samples=samples, source_hz=source_hz, bias_degps=bias_degps,
                yaw_updates=updates, first_valid_s=first_valid, scored_samples=len(errors),
                unscored_after_warmup=max(0, samples-200)-len(errors),
                rmse_vy_mps=float(np.sqrt(np.mean(error_array[:, 0]**2))) if errors else None,
                rmse_beta_deg=float(np.sqrt(np.mean(error_array[:, 1]**2))) if errors else None,
                rmse_bias_degps=float(np.sqrt(np.mean(error_array[:, 2]**2))) if errors else None,
                max_abs_bias_error_degps=float(np.max(np.abs(error_array[:, 2]))) if errors else None,
                latency_ms=dict(zip(("p50", "p95", "p99", "max"),
                                    map(float, np.percentile(latencies, [50, 95, 99, 100])))),
                health=dict(health), correction_modes=dict(modes), feedback_rejections=int(feedback_rejections),
                numeric_state_bytes=ekf._x.nbytes+ekf._p.nbytes,
                retained_control_entries=len(ekf._controls))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--samples", type=int, default=800)
    parser.add_argument("--seed", type=int, default=71)
    args = parser.parse_args()
    if args.samples < 300:
        parser.error("at least 300 samples required for post-warmup scoring")
    p, c, policy, life = experiment_settings()
    cases = [("straight_zero", 0., 100, lambda t: 0.),
             ("straight_positive", .3, 100, lambda t: 0.),
             ("straight_negative", -.3, 100, lambda t: 0.),
             ("constant_turn", .3, 100, lambda t: .015),
             ("steering_transient", .3, 100, lambda t: .018*sin(1.4*t)),
             ("source50", .3, 50, lambda t: .018*sin(1.4*t))]
    # Exclusive output creation: never overwrite an earlier validation result.
    with args.output.open("x", encoding="utf-8") as stream:
        result = dict(python=platform.python_version(), numpy=np.__version__,
                      platform=platform.platform(), machine=platform.machine(), processor=platform.processor(),
                      nominal=asdict(p), config=asdict(c), policy=asdict(policy), lifecycle=asdict(life),
                      methodology="single-seed smoke; 2 s warmup; M3-only timing includes Python allocation/GC; no pacing",
                      cases=[run_case(*case, samples=args.samples, seed=args.seed) for case in cases])
        json.dump(result, stream, indent=2)
    print(args.output)


if __name__ == "__main__":
    main()
