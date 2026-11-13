"""M5-to-M6 interface, physical RLS math and exact closed-gate freeze."""

from dataclasses import replace

import numpy as np
import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m6_demo import authorized_sequence, rls_settings, run_demo
from vde.parameter_rls import CorneringRLS, RLSReason as R
from vde.excitation_richness import physical_design


@pytest.fixture(scope="module")
def sequence():
    return list(authorized_sequence())


def estimator(config=None):
    return CorneringRLS(synthetic_settings("sine_steer").nominal, config or rls_settings())


def first_open(sequence):
    return next(row for row in sequence if row[1].m5.decision.gate_open)


def test_full_demo_deterministic_and_phase_freeze():
    demo = run_demo()
    assert demo == run_demo()
    assert demo["final_error_l2"] < demo["initial_error_l2"]*.01
    assert demo["final"]["update_count"] == 97
    phases = demo["phases"]
    assert phases["straight"]["before"]["theta"] == phases["straight"]["after"]["theta"]
    assert phases["straight"]["before"]["covariance"] == phases["straight"]["after"]["covariance"]
    assert phases["correction_loss"]["before"]["theta"] == phases["correction_loss"]["after"]["theta"]
    assert phases["correction_loss"]["before"]["covariance"] == phases["correction_loss"]["after"]["covariance"]
    assert all(p["frozen_on_every_skip"] for p in phases.values())
    for row in demo["trace"]:
        if row["m6"]["updated"]:
            assert row["gate_open"] and row["observation_added"]
            assert row["ay_target"] == row["m5_ay_corr"]


def test_no_backfill_when_dwell_window_complete(sequence):
    model = estimator()
    initial = model.result()
    for _, out, obs in sequence:
        result = model.update(out.m5, obs)
        if out.m5.decision.gate_open:
            assert result.update_count == 1 and out.m5.decision.observations == 4
            # The three prior window observations were NOT used by RLS.
            break
        assert result.theta == initial.theta and result.covariance == initial.covariance


def test_open_without_current_added_observation_freezes(sequence):
    _, out, obs = first_open(sequence)
    context = replace(out.m5, decision=replace(out.m5.decision, observation_added=False))
    model = estimator()
    before = model.result()
    result = model.update(context, obs)
    assert result.reason is R.NO_NEW_OBSERVATION
    assert (result.theta, result.covariance) == (before.theta, before.covariance)


def test_duplicate_and_backward_do_not_update(sequence):
    _, out, obs = first_open(sequence)
    model = estimator()
    accepted = model.update(out.m5, obs)
    duplicate = model.update(out.m5, obs)
    assert accepted.updated and duplicate.reason is R.REPLAY
    assert duplicate.update_count == 1
    assert (duplicate.theta, duplicate.covariance) == (accepted.theta, accepted.covariance)
    _, older_out, older_obs = sequence[0]
    assert model.update(older_out.m5, older_obs).reason is R.REPLAY


def test_reused_sources_cannot_update_even_if_upstream_added_flag_is_wrong(sequence):
    index = next(i for i, (_, out, _) in enumerate(sequence) if out.m5.decision.gate_open)
    _, out, obs = sequence[index]
    _, next_out, next_obs = sequence[index+1]
    model = estimator()
    before = model.update(out.m5, obs)
    frame = next_out.m5.frame
    frame = replace(frame, **{name: replace(getattr(frame, name), signal=replace(
        getattr(frame, name).signal, source_t=obs.source_times[i]))
        for i, name in enumerate(("v", "delta_road", "r_corr", "ay_corr"))})
    vy = replace(next_out.m5.vy, signal=replace(next_out.m5.vy.signal, source_t=obs.source_times[4]))
    next_obs = replace(next_obs, source_times=obs.source_times, ay_corr=frame.ay_corr.signal,
                       yaw_accel=replace(next_obs.yaw_accel, source_t=obs.ay_corr.source_t))
    result = model.update(replace(next_out.m5, frame=frame, vy=vy), next_obs)
    assert result.reason is R.SOURCE
    assert result.theta == before.theta and result.covariance == before.covariance


def test_forgetting_once_batch_equations(sequence):
    _, out, obs = first_open(sequence)
    config = replace(rls_settings(), forgetting=.8)
    model = estimator(config)
    before = model.result()
    phi = physical_design(out.m5.frame.v.signal.value, out.m5.vy.signal.value,
                          out.m5.frame.delta_road.signal.value, out.m5.frame.r_corr.signal.value, model.geometry)
    p = np.array(before.covariance)/config.forgetting
    noise = np.diag(config.measurement_variances)
    # Independent weighted-information form of a single two-row update.
    expected_p = np.linalg.inv(np.linalg.inv(p)+phi.T @ np.linalg.solve(noise, phi))
    expected_theta = expected_p @ (np.linalg.solve(p, before.theta)+phi.T @ np.linalg.solve(
        noise, [obs.ay_corr.value, obs.yaw_accel.value]))
    result = model.update(out.m5, obs)
    assert result.updated and result.update_count == 1
    np.testing.assert_allclose(result.theta, expected_theta, atol=1e-11)
    np.testing.assert_allclose(result.covariance, expected_p, atol=1e-11)
    wrong_p = np.linalg.inv(np.linalg.inv(np.array(before.covariance)/config.forgetting**2)
                            +phi.T @ np.linalg.solve(noise, phi))
    assert not np.allclose(result.covariance, wrong_p)


@pytest.mark.parametrize("fault", ["missing", "frame", "epoch", "time", "sources", "ay_mismatch", "ay_invalid",
                                  "yaw_invalid", "yaw_nan", "yaw_future", "yaw_source", "context_identity", "vy_missing"])
def test_bad_observation_freezes(sequence, fault):
    _, out, obs = first_open(sequence)
    context = out.m5
    if fault == "missing":
        obs = None
    elif fault == "frame":
        obs = replace(obs, frame_id=replace(obs.frame_id, cycle_id=0))
    elif fault == "epoch":
        obs = replace(obs, m3_epoch=1)
    elif fault == "time":
        obs = replace(obs, t=obs.t-.01)
    elif fault == "sources":
        obs = replace(obs, source_times=(0.,)*5)
    elif fault == "ay_mismatch":
        obs = replace(obs, ay_corr=replace(obs.ay_corr, value=obs.ay_corr.value+.1))
    elif fault == "ay_invalid":
        obs = replace(obs, ay_corr=replace(obs.ay_corr, valid=False))
    elif fault == "yaw_invalid":
        obs = replace(obs, yaw_accel=replace(obs.yaw_accel, valid=False))
    elif fault == "yaw_nan":
        obs = replace(obs, yaw_accel=replace(obs.yaw_accel, value=float("nan")))
    elif fault == "yaw_future":
        obs = replace(obs, yaw_accel=replace(obs.yaw_accel, source_t=obs.t+.01))
    elif fault == "yaw_source":
        obs = replace(obs, yaw_accel=replace(obs.yaw_accel, source_t=obs.t-.01))
    elif fault == "context_identity":
        context = replace(context, decision=replace(context.decision, m3_epoch=1))
    else:
        context = replace(context, vy=None)
    model = estimator()
    before = model.result()
    result = model.update(context, obs)
    assert not result.updated
    assert (result.theta, result.covariance) == (before.theta, before.covariance)


def test_candidate_out_of_bounds_is_atomic_and_not_retried():
    _, out, obs = first_open(list(authorized_sequence((1000., 1000.))))
    model = estimator()
    before = model.result()
    result = model.update(out.m5, obs)
    assert result.reason is R.BOUNDS and result.update_count == 0
    assert result.theta == before.theta and result.covariance == before.covariance
    assert model.update(out.m5, obs).reason is R.REPLAY


def test_closed_gate_does_not_forget_or_require_target(sequence):
    model = estimator()
    before = model.result()
    for _, out, _ in sequence[:10]:
        result = model.update(out.m5, None)
        assert result.reason is R.GATE_CLOSED
        assert result.theta == before.theta and result.covariance == before.covariance


def test_epoch_change_requires_new_estimator(sequence):
    _, out, obs = first_open(sequence)
    model = estimator()
    before = model.update(out.m5, obs)
    frame = replace(out.m5.frame, m3_epoch=1)
    decision = replace(out.m5.decision, m3_epoch=1)
    result = model.update(replace(out.m5, frame=frame, decision=decision), replace(obs, m3_epoch=1))
    assert result.reason is R.IDENTITY
    assert result.theta == before.theta and result.covariance == before.covariance


@pytest.mark.parametrize("field,value", [("forgetting",0.),("forgetting",1.1),
    ("initial_covariance",((1.,2.),(2.,1.))), ("measurement_variances",(.04,0.)),
    ("lower_bounds",(101.,10.)), ("max_age_s",float("nan"))])
def test_invalid_configuration(field, value):
    with pytest.raises(ValueError):
        replace(rls_settings(), **{field: value})
