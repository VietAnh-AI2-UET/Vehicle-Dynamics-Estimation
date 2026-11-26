"""Validate offline benchmark bookkeeping independently of accuracy claims."""

from dataclasses import replace

import pytest

from benchmarks.m2_robustness import (
    Experiment, ObservedInitializer, Scenario, aggregate, configurations,
    ego_stream, error_metrics, quantile, run_trial, seed_for, summarize, wilson, within_target,
)
from vde.bias_removal import BiasReason, YawBiasInitializer


def test_generator_deterministic_and_held_source_is_real_hold():
    case = Scenario("held", source_hz=50)
    a = list(ego_stream(case, 123, 0.1))
    assert a == list(ego_stream(case, 123, 0.1))
    assert a[0].r == a[1].r
    assert a[0].v == a[1].v
    assert a[1].t == 0.01
    assert a[2].r.source_t == 0.02
    assert seed_for(1, "x", 1) == seed_for(1, "x", 1)
    assert seed_for(1, "x", 1) != seed_for(1, "x", 2)


def test_instrumentation_does_not_change_runtime_results():
    cfg = configurations()["base21"]
    plain, observed = YawBiasInitializer(cfg), ObservedInitializer(cfg)
    for sample in ego_stream(Scenario("spikes", fraction=0.2), 1234, 1.0):
        assert plain.update(sample) == observed.update(sample)


@pytest.mark.parametrize("method", ["mean", "median"])
def test_accepted_shadow_methods_equal_explicit_common_policy_variants(method):
    cfg = configurations()["base21"]
    class AlternativeInitializer(YawBiasInitializer):
        def _candidate(self):
            reason = super()._candidate()
            if reason is None:
                self._diagnostics = replace(self._diagnostics,
                                            candidate_radps=aggregate(self._window, cfg)[method])
            return reason
    case = Scenario("comparison", fraction=0.05)
    actual, observed = AlternativeInitializer(cfg), ObservedInitializer(cfg)
    for s in ego_stream(case, 44, 1.0):
        baseline, current = actual.update(s), observed.update(s)
        assert baseline.accepted_t == current.accepted_t
        if current.valid_yaw_bias:
            assert baseline.bias_r == pytest.approx(aggregate(observed.accepted_window, cfg)[method])


def test_no_acceptance_is_not_a_success_or_zero_error():
    cfg = configurations()["base21"]
    exp = Experiment(trials=3, duration_s=0.2)
    trials = [run_trial(Scenario("short"), cfg, exp, i) for i in range(3)]
    row = summarize(trials, exp)
    assert row["nonconvergence_rate"] == 1
    assert row["no_window_rate"] == 1
    assert row["methods"]["mean"]["accepted"]["mae"] is None
    assert row["methods"]["mean"]["ac04_pass_all_trials"] == 0


def test_false_motion_and_terminal_bias_change_are_scored():
    cfg, exp = configurations()["base21"], Experiment(duration_s=2.0)
    hidden = run_trial(Scenario("hidden", motion="hidden_rotation", actual_rotation=0.3), cfg, exp, 0)
    assert hidden["false_motion"] and hidden["accepted"]
    assert hidden["accepted_errors"]["mad_inlier_mean"] > 0.1
    held = run_trial(Scenario("step", bias_step=0.3), cfg, exp, 0)
    assert abs(held["terminal_errors"]["mad_inlier_mean"]) > 0.25
    assert abs(held["accepted_errors"]["mad_inlier_mean"]) < 0.1


def test_metrics_percentiles_and_rate_denominators():
    assert quantile([0, 10], 0.95) == 9.5
    assert quantile([], 0.95) is None
    assert error_metrics([-1, 1])["mae"] == 1
    assert error_metrics([-1, 1])["rmse"] == 1
    lo, hi = wilson(0, 300)
    assert lo == pytest.approx(0, abs=1e-15) and 0 < hi < 0.02
    assert error_metrics([])["mae"] is None


def test_inclusive_threshold_roundoff_does_not_fail_quantization_boundary():
    assert within_target(0.10000000000000003, 0.1)
    assert within_target(-0.10000000000000003, 0.1)
    assert not within_target(0.100001, 0.1)
    exp = Experiment(trials=1, duration_s=0.5)
    trial = run_trial(Scenario("boundary"), configurations()["base21"], exp, 0)
    for key in ("accepted_errors", "first_window_errors", "terminal_errors"):
        trial[key] = {m: 0.10000000000000003 for m in trial[key]}
    scored = summarize([trial], exp)["methods"]["mad_inlier_mean"]
    assert scored["ac04_pass_all_trials"] == 1
    assert scored["first_window_pass_all_trials"] == 1
    assert scored["terminal_pass_all_trials"] == 1
    assert scored["bad_acceptance_count"] == 0


def test_captured_first_window_not_selected_only_for_quality():
    cfg = configurations()["base21"]
    estimator = ObservedInitializer(cfg)
    for i, s in enumerate(ego_stream(Scenario("empty"), 123, 0.3)):
        s = replace(s, r=replace(s.r, value=0.005 if i % 2 else -0.005))
        result = estimator.update(s)
    assert estimator.first_window is not None
    assert estimator.accepted_window is None
    assert result.reason is BiasReason.INLIER_COUNT
    assert len(estimator.first_window) == cfg.min_samples
