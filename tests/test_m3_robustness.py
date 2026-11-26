"""Deterministic scientific controls, not production threshold calibration."""

from dataclasses import fields, replace
import gc
from math import degrees, radians

import numpy as np
import pytest

import benchmarks.m3_robustness as benchmark
from benchmarks.m3_pipeline import EgoSample, PipelineRunner


def test_sweep_is_explicit_and_covers_required_factors():
    cases = benchmark.cases()
    assert len({c.name for c in cases}) == len(cases)
    for field in ("cf_factor", "cr_factor", "mass_factor", "inertia_factor", "steering_gain"):
        assert min(getattr(c, field) for c in cases) < 1 < max(getattr(c, field) for c in cases)
    assert {3., 5., 10., 15., 25., 35.} <= {c.speed_mps for c in cases}
    assert {"straight", "constant", "step", "sine"} <= {c.maneuver for c in cases}
    assert {0., .9, .99} <= {c.noise_rho for c in cases}
    assert min(c.drift_degps_per_s for c in cases) < 0 < max(c.drift_degps_per_s for c in cases)
    assert any(c.declared_noise_sd_radps is not None for c in cases)


@pytest.mark.parametrize("change", [dict(speed_mps=0), dict(mass_factor=-1), dict(noise_rho=1),
                                  dict(noise_sd_radps=-1), dict(declared_noise_sd_radps=0)])
def test_invalid_experiment_rejected(change):
    with pytest.raises(ValueError):
        benchmark.Case("invalid", **change)


def test_paired_seed_and_causal_fixture_prefix():
    case = benchmark.Case("correlated", noise_rho=.9)
    short = list(benchmark.experiment_stream(case, samples=100, seed=71))
    long = list(benchmark.experiment_stream(case, samples=200, seed=71))
    assert short == long[:100]
    other = list(benchmark.experiment_stream(case, samples=100, seed=72))
    assert short != other
    assert not any("truth" in f.name or "reference" in f.name for f in fields(EgoSample))


def test_inertia_followup_excites_dynamics_after_the_fault():
    baseline = benchmark.Case("late", maneuver="step", step_start_s=2.5)
    changed = replace(baseline, inertia_factor=.8)
    a = list(benchmark.experiment_stream(baseline, samples=300, seed=71))
    b = list(benchmark.experiment_stream(changed, samples=300, seed=71))
    assert a[:250] == b[:250]
    assert a[250][0].steering_wheel_angle.value > 0
    assert a[251][1][2] == b[251][1][2]  # Same true gyro bias.
    assert abs(a[251][1][0]-b[251][1][0]) > 1e-8
    assert a[251][0].raw.ego.r.value != b[251][0].raw.ego.r.value


def test_steady_turn_ambiguity_is_not_detectable_from_assimilated_ego():
    case = benchmark.Case("ambiguous", moving_start=True, noise_sd_radps=0.)
    settings = benchmark.settings_for(case)
    p = settings.nominal
    actual_a = benchmark.equilibrium(p, 15., .015)
    actual_b = benchmark.equilibrium(replace(p, cf_n_per_rad=.8*p.cf_n_per_rad), 15., .015)
    bias_a = radians(.3)
    bias_b = bias_a + actual_a[1]-actual_b[1]
    assert abs(degrees(bias_b-bias_a)) > .1
    np.testing.assert_allclose(actual_a[1]+bias_a, actual_b[1]+bias_b, atol=1e-15)
    a, b = PipelineRunner(settings), PipelineRunner(settings)
    for ego, _ in benchmark.experiment_stream(case, samples=600, seed=71):
        raw = ego.raw
        # Two physical yaw/bias combinations produce one identical gyro record.
        # Other fixture channels are identical and are not independent yaw
        # witnesses. No physical-state/bias truth enters either runner.
        yaw = replace(raw.ego.r, value=float(actual_a[1]+bias_a))
        raw = replace(raw, ego=replace(raw.ego, r=yaw))
        sample = replace(ego, raw=raw, steering_wheel_angle=replace(ego.steering_wheel_angle,
                                                                  value=.015*p.steering_ratio))
        x, y = a.step(sample), b.step(sample)
        assert x.estimate == y.estimate and x.correction == y.correction
    assert x.estimate.yaw_bias_valid
    assert abs(degrees(x.estimate.total_yaw_bias_radps-bias_b)) > .1


def test_mismatch_can_be_false_valid_with_small_pre_gate_nis():
    case = benchmark.Case("cf", cf_factor=.8)
    result = benchmark.evaluate(case, samples=600, seed=71)
    assert result["counts"]["false_valid_bias"] > 0
    assert result["nis_all"]["mean"] < benchmark.settings_for(case).ekf.innovation_nis_limit
    assert result["bias_nees"]["mean"] > 1


def test_noise_mismatch_retains_rejected_innovations():
    bad = benchmark.Case("bad_R", noise_sd_radps=.002, moving_start=True)
    result = benchmark.evaluate(bad, samples=400, seed=20261110)
    assert result["nis_all"]["n"] > result["nis_accepted"]["n"]
    assert result["counts"]["innovation_rejected"] > 0
    assert result["nis_all"]["mean"] > result["nis_accepted"]["mean"]
    declared = replace(bad, declared_noise_sd_radps=.002)
    matched = benchmark.evaluate(declared, samples=400, seed=20261110)
    assert matched["availability"] > result["availability"]
    assert benchmark.settings_for(bad).ekf.yaw_variance == 1e-8


def test_aggregate_denominators_include_nonconvergence():
    case = benchmark.Case("nominal")
    valid = benchmark.evaluate(case, samples=400, seed=71)
    missing = benchmark.evaluate(benchmark.Case("lockout", noise_sd_radps=.002, moving_start=True),
                                 samples=400, seed=20262119)
    assert missing["no_post_warmup_convergence"]
    result = benchmark.summarize_trials([valid, missing])
    assert result["no_convergence_trials"] == 1
    assert result["availability"] == .5
    assert result["counts"]["invalid_bias"] == 200
    assert result["pooled_valid_errors"]["bias_degps"]["n"] == 200
    assert result["trial_bias_rmse"]["n"] == 1


def test_truth_changes_metrics_not_runtime_diagnostics(monkeypatch):
    case = benchmark.Case("nominal")
    baseline = benchmark.evaluate(case, samples=400, seed=71)
    stream = benchmark.experiment_stream
    def shifted(*args, **kwargs):
        for ego, truth in stream(*args, **kwargs):
            yield ego, (truth[0]+10., truth[1]+1., truth[2]+1.)
    monkeypatch.setattr(benchmark, "experiment_stream", shifted)
    changed = benchmark.evaluate(case, samples=400, seed=71)
    assert baseline["health"] == changed["health"]
    assert baseline["nis_all"] == changed["nis_all"]
    assert baseline["counts"]["feedback_approved"] == changed["counts"]["feedback_approved"]
    assert baseline["metrics"] != changed["metrics"]
    assert changed["false_valid_fraction_valid"] == 1.


def test_empty_distribution_and_zero_variance_lag_are_unresolved():
    assert benchmark.distribution([])["mean"] is None
    assert benchmark.lag1([1., 1., 1.]) is None
    with pytest.raises(ValueError):
        benchmark.summarize_trials([])


def test_repeated_profile_retains_all_runs_and_outliers():
    callbacks = list(gc.callbacks)
    result = benchmark.profile_loop(repeats=2, samples=400)
    assert gc.callbacks == callbacks
    assert len(result["runs"]) == 10
    assert result["wall_ms"]["n"] == 4000
    assert result["overruns"] == sum(len(run["overrun_events"]) for run in result["runs"])
    for run in result["runs"]:
        assert len(run["wall_samples_ms"]) == len(run["cpu_samples_ms"]) == 400
        assert len(run["overrun_events"]) == sum(ms > 10. for ms in run["wall_samples_ms"])
        assert run["thread_cpu_ms"]["n"] == 400
    assert len(result["attribution"]) == 5
    assert all(rows for rows in result["attribution"].values())
