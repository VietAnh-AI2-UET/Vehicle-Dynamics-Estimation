"""Synthetic ego-only tests; settings are illustrative, never vehicle calibration."""

from dataclasses import fields, replace
from math import degrees, radians, sin
import random
from statistics import fmean, median

import pytest

from vde.bias_removal import (
    BiasReason, BiasState, GateReason, GateSample, Signal, StandstillGateConfig,
    WheelProfile, YawBiasConfig, YawBiasInitializer,
)


@pytest.fixture
def config():
    gate = StandstillGateConfig(
        wheel_profile=WheelProfile.REQUIRED_ALL,
        vehicle_enter_mps=0.05, vehicle_exit_mps=0.10,
        wheel_enter_mps=0.04, wheel_exit_mps=0.08,
        entry_dwell_s=0.05, max_step_s=0.025,
        standstill_max_age_s=0.025, speed_max_age_s=0.025,
        yaw_max_age_s=0.025, yaw_window_samples=5, yaw_min_samples=5,
        yaw_min_span_s=0.04, yaw_max_range_radps=0.2,
        yaw_max_slope_radps2=10.0,
    )
    return YawBiasConfig(
        gate=gate, window_samples=21, min_samples=21, min_span_s=0.20,
        min_inliers=16, min_inlier_ratio=0.8, min_inlier_span_s=0.16,
        mad_scale_factor=1.4826, inlier_sigma_multiplier=3.5,
        inlier_floor_radps=0.0002, max_robust_scale_radps=0.001,
        min_half_inliers=4, max_half_shift_radps=0.0005,
        accel_max_age_s=0.025,
    )


def ego(i, yaw=0.0, *, moving=False, standstill=True, held_50hz=False):
    t = round(i * 0.01, 8)
    source_t = round((i // 2) * 0.02, 8) if held_50hz else t
    speed = 10.0 if moving else 0.0
    return GateSample(t, Signal(standstill, True, source_t),
                      Signal(speed, True, source_t), Signal(yaw, True, t),
                      tuple(Signal(speed, True, source_t) for _ in range(4)))


def accepted(config, bias=radians(0.3)):
    estimator = YawBiasInitializer(config)
    result = None
    for i in range(30):
        result = estimator.update(ego(i, bias))
    assert result.reason is BiasReason.ACCEPTED
    return estimator, result


@pytest.mark.parametrize("bias", [radians(0.3), 0.0, radians(-0.3)])
def test_gaussian_bias_ac04(config, bias):
    rng = random.Random(42)
    estimator = YawBiasInitializer(config)
    for i in range(60):
        yaw = bias + rng.gauss(0.0, radians(0.01))
        result = estimator.update(ego(i, yaw))
    assert result.valid_yaw_bias
    assert abs(result.bias_r - bias) <= radians(0.1)
    assert result.r_corrected == yaw - result.applied_bias_r
    assert result.yaw_bias_applied


def test_zero_mad_all_zero_and_real_zero_bias_valid(config):
    _, result = accepted(config, 0.0)
    assert result.bias_r == 0.0
    assert result.valid_yaw_bias
    assert result.diagnostics.mad_radps == 0.0
    assert result.diagnostics.robust_scale_radps == 0.0
    assert result.diagnostics.cutoff_radps == config.inlier_floor_radps


def test_no_prequalification_collection_or_premature_acceptance(config):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        result = estimator.update(ego(i, radians(0.3)))
        assert result.diagnostics.samples == max(0, i - 8)
        if i < 29:
            assert not result.valid_yaw_bias
            assert result.bias_r is None
            assert result.applied_bias_r == 0.0
            assert result.r_corrected == radians(0.3)
            assert not result.yaw_bias_applied
    assert result.accepted_t == 0.29
    assert result.diagnostics.span_s == pytest.approx(0.20)


def test_quantization_and_isolated_spike_mad_rejection(config):
    bias = radians(0.3)
    estimator = YawBiasInitializer(config)
    for i in range(30):
        noise = (i % 3 - 1) * 0.00001
        result = estimator.update(ego(i, bias + noise + (0.08 if i == 20 else 0.0)))
    assert result.valid_yaw_bias
    assert result.diagnostics.inliers == 20
    assert abs(result.bias_r - bias) < 0.00002
    assert result.gate.qualified


def test_zero_mad_spike_uses_floor(config):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        result = estimator.update(ego(i, 0.08 if i == 20 else 0.0))
    assert result.valid_yaw_bias and result.bias_r == 0
    assert result.diagnostics.inliers == 20
    assert result.diagnostics.mad_radps == 0


def test_excess_contamination_rejects_then_recovers(config):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        # Seven separated contaminants among 21 calibration observations.
        result = estimator.update(ego(i, 0.08 if i >= 9 and i % 3 == 0 else 0.0))
    assert not result.valid_yaw_bias
    assert result.state is BiasState.DEGRADED
    assert result.reason is BiasReason.INLIER_COUNT
    assert result.diagnostics.inliers == 14
    for i in range(30, 60):
        result = estimator.update(ego(i))
    assert result.valid_yaw_bias


@pytest.mark.parametrize("kind,reason", [
    ("spread", BiasReason.SCALE), ("trend", BiasReason.UNSTABLE),
])
def test_rejects_high_scale_and_temporal_drift(config, kind, reason):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        yaw = (i % 3 - 1) * 0.005 if kind == "spread" else 0.0001 * i
        result = estimator.update(ego(i, yaw))
    assert not result.valid_yaw_bias
    assert result.reason is reason


def test_zero_mad_two_level_contamination_is_not_false_success(config):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        result = estimator.update(ego(i, 0.005 if i % 2 else -0.005))
    assert result.reason is BiasReason.INLIER_COUNT
    assert not result.valid_yaw_bias


def test_inlier_ratio_guard_is_independent_of_count(config):
    estimator = YawBiasInitializer(replace(config, min_inliers=12, min_inlier_ratio=0.9))
    for i in range(30):
        result = estimator.update(ego(i, 0.08 if i in (12, 16, 20, 24) else 0.0))
    assert result.diagnostics.inliers == 17
    assert result.reason is BiasReason.INLIER_RATIO


def test_inlier_span_guard(config):
    estimator = YawBiasInitializer(replace(config, min_inlier_ratio=0.7))
    for i in range(30):
        result = estimator.update(ego(i, 0.08 if i in (9, 10, 11, 28, 29) else 0.0))
    assert result.diagnostics.inliers == 16
    assert result.reason is BiasReason.INLIER_SPAN


def test_temporal_coverage_guard(config):
    cfg = replace(config, min_inlier_ratio=0.7, min_half_inliers=8)
    estimator = YawBiasInitializer(cfg)
    for i in range(30):
        result = estimator.update(ego(i, 0.08 if i in (10, 11, 12, 13, 14) else 0.0))
    assert result.reason is BiasReason.TEMPORAL_COVERAGE


def test_count_without_span_never_qualifies(config):
    estimator = YawBiasInitializer(replace(config, min_span_s=0.3))
    for i in range(100):
        result = estimator.update(ego(i))
    assert result.reason is BiasReason.INSUFFICIENT_SPAN
    assert not result.valid_yaw_bias


def test_bank_and_grade_are_not_calibrated(config):
    estimator = YawBiasInitializer(config)
    bank_projection = 9.81 * sin(radians(3))
    grade_and_unknown_bias = 9.81 * sin(radians(4)) + 0.1
    for i in range(40):
        result = estimator.update(
            ego(i, radians(0.3)), ax=Signal(grade_and_unknown_bias, True, i / 100),
            ay=Signal(bank_projection, True, i / 100),
        )
    assert result.valid_yaw_bias
    assert result.valid_ax_sample and result.valid_ay_sample
    assert result.ax_corrected == grade_and_unknown_bias
    assert result.ay_corrected == bank_projection
    assert result.bias_ax is None and result.bias_ay is None
    assert not result.valid_ax_bias and not result.valid_ay_bias


def test_moving_startup_is_healthy_uncalibrated_passthrough(config):
    estimator = YawBiasInitializer(config)
    for i in range(100):
        result = estimator.update(ego(i, 0.2, moving=True))
    assert result.state is BiasState.UNINITIALIZED
    assert result.bias_r is None and not result.valid_yaw_bias
    assert result.valid_r_sample and result.r_corrected == 0.2
    assert result.diagnostics.samples == 0


def test_turning_bias_hold_changing_bias_and_no_double_subtraction(config):
    estimator, first = accepted(config)
    for i in range(30, 80):
        raw = 0.2 + radians(0.3) + (radians(0.2) if i >= 50 else 0.0)
        result = estimator.update(ego(i, raw, moving=True))
        assert result.state is BiasState.HOLD
        assert result.bias_r == first.bias_r
        assert result.applied_bias_r == first.bias_r
        assert result.r_corrected == raw - first.bias_r
        assert result.diagnostics == first.diagnostics


def test_locked_estimate_does_not_relearn_at_later_stop(config):
    estimator, first = accepted(config)
    for i in range(30, 100):
        result = estimator.update(ego(i, radians(0.5), moving=i < 40))
    assert result.state is BiasState.VALID
    assert result.bias_r == first.bias_r


def test_interrupted_window_clears_and_recovers(config):
    estimator = YawBiasInitializer(config)
    for i in range(20):
        estimator.update(ego(i))
    assert estimator._diagnostics.samples == 11
    result = estimator.update(ego(20, moving=True))
    assert result.diagnostics.samples == 0
    for i in range(21, 50):
        result = estimator.update(ego(i))
        assert not result.valid_yaw_bias
    assert estimator.update(ego(50)).valid_yaw_bias


def test_gate_rejected_spike_never_collected(config):
    estimator = YawBiasInitializer(config)
    for i in range(20):
        estimator.update(ego(i))
    result = estimator.update(ego(20, 0.5))
    assert result.gate.reason is GateReason.YAW_UNSTABLE
    assert result.state is BiasState.DEGRADED
    assert result.diagnostics.samples == 0
    for i in range(21, 60):
        result = estimator.update(ego(i))
    assert result.valid_yaw_bias


@pytest.mark.parametrize("fault", ["missing", "stale", "invalid", "nan", "inf", "changed_hold"])
def test_invalid_yaw_not_manufactured_and_bias_validity_independent(config, fault):
    estimator, first = accepted(config)
    bad = {
        "missing": None, "stale": Signal(0.0, True, 0.0),
        "invalid": Signal(0.0, False, 0.30), "nan": Signal(float("nan"), True, 0.30),
        "inf": Signal(float("inf"), True, 0.30),
        "changed_hold": Signal(0.0, True, 0.29),
    }[fault]
    result = estimator.update(replace(ego(30), r=bad))
    assert result.state is BiasState.DEGRADED
    assert result.bias_r == first.bias_r and result.valid_yaw_bias
    assert not result.valid_r_sample and result.r_corrected is None
    assert result.applied_bias_r is None and not result.yaw_bias_applied
    assert estimator.update(ego(31)).valid_r_sample


@pytest.mark.parametrize("channel", ["standstill", "v", "r"])
def test_missing_evidence_interrupts_pending_calibration(config, channel):
    estimator = YawBiasInitializer(config)
    for i in range(20):
        estimator.update(ego(i))
    result = estimator.update(replace(ego(20), **{channel: None}))
    assert result.diagnostics.samples == 0
    assert not result.valid_yaw_bias


@pytest.mark.parametrize("channel", ["standstill", "v", "r"])
@pytest.mark.parametrize("fault", ["stale", "invalid"])
def test_bad_metadata_clears_pending_window(config, channel, fault):
    estimator = YawBiasInitializer(config)
    for i in range(20):
        estimator.update(ego(i))
    current = ego(20)
    signal = getattr(current, channel)
    broken = replace(signal, source_t=0.0) if fault == "stale" else replace(signal, valid=False)
    result = estimator.update(replace(current, **{channel: broken}))
    assert result.state is BiasState.DEGRADED
    assert result.diagnostics.samples == 0
    assert result.bias_r is None


def test_arithmetic_overflow_does_not_manufacture_corrected_yaw(config):
    estimator, _ = accepted(config, 8e307)
    result = estimator.update(ego(30, -1.1e308))
    assert result.valid_yaw_bias
    assert not result.valid_r_sample
    assert result.r_corrected is None and result.applied_bias_r is None
    assert result.reason is BiasReason.MEASUREMENT_INVALID


def test_window_numeric_failure_is_rejected(config):
    estimator = YawBiasInitializer(config)
    for i in range(30):
        result = estimator.update(ego(i, 1e308))
    assert result.reason is BiasReason.NUMERIC
    assert not result.valid_yaw_bias and result.bias_r is None


def test_measurement_health_independent_of_gate_and_other_axes(config):
    estimator, _ = accepted(config)
    current = replace(ego(30), standstill=None)
    result = estimator.update(current, ax=Signal(float("nan"), True, 0.30),
                              ay=Signal(0.51, True, 0.30))
    assert result.state is BiasState.DEGRADED
    assert result.valid_r_sample and result.yaw_bias_applied
    assert not result.valid_ax_sample and result.ax_corrected is None
    assert result.valid_ay_sample and result.ay_corrected == 0.51


def test_repeated_source_does_not_supply_independent_samples(config):
    cfg = replace(config, gate=replace(config.gate, yaw_max_age_s=1.0))
    estimator = YawBiasInitializer(cfg)
    for i in range(60):
        s = ego(i)
        source = min(s.t, 0.09)
        result = estimator.update(replace(s, r=Signal(0.0, True, source)))
    assert result.diagnostics.samples == 1
    assert not result.valid_yaw_bias


def test_no_prequalification_held_source_reused(config):
    estimator = YawBiasInitializer(config)
    for i in range(9):
        estimator.update(ego(i))
    result = estimator.update(replace(ego(9), r=Signal(0.0, True, 0.08)))
    assert result.gate.qualified
    assert result.diagnostics.samples == 0
    assert result.reason is BiasReason.WAIT_SOURCE
    assert estimator.update(ego(10)).diagnostics.samples == 1


def test_50hz_all_source_metadata_on_100hz_grid(config):
    cfg = replace(config, min_span_s=0.4, min_inlier_span_s=0.32)
    estimator = YawBiasInitializer(cfg)
    for i in range(80):
        s = ego(i, radians(0.3), held_50hz=True)
        source = round((i // 2) * 0.02, 8)
        result = estimator.update(replace(s, r=Signal(radians(0.3), True, source)))
        if i < 54:
            assert not result.valid_yaw_bias
    assert result.valid_yaw_bias
    assert result.diagnostics.samples == 21
    assert result.diagnostics.span_s == pytest.approx(0.4)


def test_reset_new_session_and_restart(config):
    estimator, first = accepted(config)
    estimator.reset("new sensor session")
    for i in range(30):
        result = estimator.update(ego(i, -radians(0.3)))
        if i < 29:
            assert result.bias_r is None
    assert result.session_id == first.session_id + 1
    assert result.reset_reason == "new sensor session"
    assert result.bias_r == pytest.approx(-radians(0.3))


@pytest.mark.parametrize("kind", ["duplicate", "backward", "gap", "nonfinite"])
def test_clock_discontinuity_clears_pending_window(config, kind):
    estimator = YawBiasInitializer(config)
    for i in range(20):
        estimator.update(ego(i))
    t = {"duplicate": 0.19, "backward": 0.18, "gap": 0.4, "nonfinite": float("nan")}[kind]
    result = estimator.update(replace(ego(20), t=t))
    assert result.state is BiasState.DEGRADED
    assert result.diagnostics.samples == 0
    assert result.r_corrected is None
    assert result.bias_r is None


def test_clock_fault_retains_accepted_session_bias_until_explicit_reset(config):
    estimator, first = accepted(config)
    result = estimator.update(ego(40))
    assert result.state is BiasState.DEGRADED
    assert result.valid_yaw_bias and result.bias_r == first.bias_r
    assert not result.valid_r_sample
    result = estimator.update(ego(41, moving=True))
    assert result.state is BiasState.HOLD
    assert result.bias_r == first.bias_r


def test_causality_determinism_and_reference_isolation(config):
    rng = random.Random(11)
    prefix = [ego(i, radians(0.3) + rng.gauss(0.0, 0.00005)) for i in range(40)]
    def run(stream):
        estimator = YawBiasInitializer(config)
        return [estimator.update(s) for s in stream]
    baseline = run(prefix)
    assert baseline == run(prefix)
    assert baseline == run(prefix + [ego(40, 0.1, moving=True)])[:40]
    assert baseline == run(prefix + [ego(40, -0.1)])[:40]
    # Reference changes cannot enter this typed ego-only API.
    for reference in (-100.0, 100.0):
        log_rows = [{"ego": s, "r_ref": reference, "bias_ref": reference} for s in prefix]
        assert run([row["ego"] for row in log_rows]) == baseline
    assert {f.name for f in fields(GateSample)} == {"t", "standstill", "v", "r", "wheels"}
    with pytest.raises(TypeError):
        YawBiasInitializer(config).update(prefix[0], r_ref=0.0)


def test_bounded_state_even_when_never_accepted(config):
    estimator = YawBiasInitializer(config)
    for i in range(10000):
        result = estimator.update(ego(i, 0.005 if i % 2 else -0.005))
        assert len(estimator._window) <= config.window_samples
        assert len(estimator._gate._yaw) <= config.gate.yaw_window_samples
        assert len(estimator._health_sources) <= 3
        assert result.diagnostics.samples <= config.window_samples
    assert not result.valid_yaw_bias


def test_offline_comparison_same_qualified_windows(config):
    """Known injection is evaluation truth only; never passed to the runtime."""
    bias = radians(0.3)
    print("\nscenario | mean error deg/s | median error deg/s | MAD-inlier mean error deg/s | accepted")
    for scenario in ("gaussian", "two_spikes", "excess_contamination"):
        estimator = YawBiasInitializer(config)
        rng = random.Random(20261109)
        qualified = []
        for i in range(30):
            value = bias + rng.gauss(0.0, radians(0.01))
            spike = scenario == "two_spikes" and i in (15, 24)
            excessive = scenario == "excess_contamination" and i >= 9 and i % 3 == 0
            if spike or excessive:
                value += radians(4.0)
            result = estimator.update(ego(i, value))
            if result.gate.qualified:
                qualified.append(value)
        assert len(qualified) == config.min_samples
        center = median(qualified)
        mad = median(abs(x - center) for x in qualified)
        cutoff = max(config.inlier_floor_radps,
                     config.inlier_sigma_multiplier * config.mad_scale_factor * mad)
        robust = fmean(x for x in qualified if abs(x - center) <= cutoff)
        errors = [abs(degrees(x - bias)) for x in (fmean(qualified), center, robust)]
        print(f"{scenario} | {errors[0]:.6f} | {errors[1]:.6f} | {errors[2]:.6f} | {result.valid_yaw_bias}")
        if scenario == "excess_contamination":
            assert not result.valid_yaw_bias
        else:
            assert result.valid_yaw_bias
            assert result.bias_r == pytest.approx(robust)
            assert errors[2] <= 0.1
        if scenario == "two_spikes":
            assert errors[0] > 0.1


@pytest.mark.parametrize("change", [
    {"window_samples": 1}, {"min_samples": 22}, {"min_inliers": 22},
    {"min_half_inliers": 9}, {"min_inlier_ratio": 0}, {"min_inlier_ratio": 1.1},
    {"mad_scale_factor": 0}, {"inlier_sigma_multiplier": 0}, {"inlier_floor_radps": -1},
    {"max_robust_scale_radps": -1}, {"min_span_s": 0}, {"min_inlier_span_s": 0.3},
    {"accel_max_age_s": float("inf")}, {"min_samples": True},
])
def test_bad_configuration(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)
