"""Dual-loop causality, parameter freeze and controlled comparison coverage."""

from dataclasses import replace
from itertools import islice

import numpy as np
import pytest

from benchmarks.dual_ekf import DualConfig, DualEKF
from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m5_replay_adapter import M5ReplayRunner
from benchmarks.m6_demo import rls_settings
from benchmarks.m6_dual_comparison import compare_case, run_comparison, sensor_stream
from benchmarks.m6_integrated_simulation import CorrectedYawDerivative, aligned_observation, calibrated_ay


def model():
    return DualEKF(synthetic_settings("straight").nominal, rls_settings())


@pytest.fixture(scope="module")
def evidence():
    runner = M5ReplayRunner(synthetic_settings("straight"), *experimental_settings(), allow_test_ay_correction=True)
    derivative = CorrectedYawDerivative()
    rows = []
    for _, sample, _ in islice(sensor_stream("clean_5a"), 560):
        out = runner.step(sample, corrected_ay=calibrated_ay(sample))
        target = derivative.update(out.m5.frame, out.m5.yaw_mode)
        obs, _ = aligned_observation(out.m5, target)
        rows.append((out.m5, obs))
    return rows


def test_parameter_update_affects_subsequent_state_not_current_prediction(evidence):
    dual, frozen = model(), model()
    previous = dual.theta.tolist()
    changed_state = False
    accepted = 0
    for mapped, obs in evidence:
        result = dual.update(mapped, obs)
        control = replace(mapped, decision=replace(mapped.decision, gate_open=False))
        frozen_result = frozen.update(control, obs)
        assert result["parameters_used_for_state"] == previous
        if result["updated"]:
            accepted += 1
        previous = result["theta"]
        changed_state |= not np.allclose(result["state"], frozen_result["state"], atol=1e-8, rtol=0)
    assert accepted > 0 and changed_state
    assert frozen.count == 0


def test_parameter_and_covariance_freeze_but_state_continues(evidence):
    dual = model()
    initial = dual.snapshot()
    observed_motion = False
    for mapped, obs in evidence:
        mapped = replace(mapped, decision=replace(mapped.decision, gate_open=False))
        result = dual.update(mapped, obs)
        assert result["theta"] == initial["theta"] and result["covariance"] == initial["covariance"]
        observed_motion |= abs(result["state"][1]) > .01
    assert observed_motion and dual.state_updates > 30


def test_dual_parameter_filter_does_not_use_recorded_m3_state_value(evidence):
    a, b = model(), model()
    for mapped, obs in evidence:
        changed = mapped
        if mapped.vy:
            changed = replace(mapped, vy=replace(mapped.vy, signal=replace(mapped.vy.signal,
                                                                           value=mapped.vy.signal.value+100.)))
        assert a.update(mapped, obs) == b.update(changed, obs)


def test_own_invalid_state_rejects_despite_shared_open(evidence):
    dual = model()
    for mapped, obs in evidence:
        if mapped.decision.gate_open:
            before = dual.snapshot()
            invalid = replace(mapped, frame=replace(mapped.frame, r_corr=replace(mapped.frame.r_corr,
                                  signal=replace(mapped.frame.r_corr.signal, valid=False))))
            result = dual.update(invalid, obs)
            assert not result["updated"] and result["reason"] == "own_state_invalid"
            assert result["theta"] == before["theta"] and result["covariance"] == before["covariance"]
            break
        dual.update(mapped, obs)
    else:
        raise AssertionError("no shared open in fixture")


@pytest.fixture(scope="module")
def comparison():
    return run_comparison(timing_repeats=0)


def test_baseline_reproduction_and_blockers_reported(comparison):
    clean, challenge = comparison["scenarios"]
    assert clean["methods"]["rls"]["accepted_updates"] == clean["shared_gate_open"] == 538
    assert challenge["methods"]["rls"]["accepted_updates"] == challenge["shared_gate_open"]
    assert clean["methods"]["dual"]["accepted_updates"] > 0
    assert clean["first_dual_own_rejection"]["dual"]["state_reason"] == "yaw_innovation_rejected"
    assert clean["first_dual_own_rejection"]["dual"]["state_diagnostics"]["nis"] > 25.
    for scenario in comparison["scenarios"]:
        assert all(method["freeze_on_every_skip"] for method in scenario["methods"].values())
        assert scenario["paired_update_frames"] <= scenario["methods"]["dual"]["accepted_updates"]
        assert scenario["paired_update_frames"] <= scenario["methods"]["rls"]["accepted_updates"]
        for row in scenario["trace"]:
            assert not row["dual"]["updated"] or (row["gate_open"] and row["observation_added"])
    assert challenge["methods"]["dual"]["post_step_accepted_updates"] == 0


def test_numerical_comparison_reproducible_without_desktop_timing(comparison):
    assert run_comparison(timing_repeats=0) == comparison


def test_comparable_timing_uses_same_accepted_observation_mask():
    measured = compare_case("clean_5a", measure_time=True)
    times = measured["desktop_times"]
    names = ("paired_rls_parameter", "paired_dual_parameter", "paired_rls_state_plus_parameter", "paired_dual_state_plus_parameter")
    assert all(times[name]["n"] == measured["paired_update_frames"] for name in names)
    assert all(times[name]["median_ms"] > 0 for name in names)
    assert measured["methods"]["rls"]["accepted_updates"] == 538


@pytest.mark.parametrize("change", [dict(yaw_variance=0.), dict(parameter_process_variances=(-1., .04)),
                                    dict(min_yaw_updates=True)])
def test_invalid_research_configuration(change):
    with pytest.raises(ValueError):
        DualConfig(**change)
