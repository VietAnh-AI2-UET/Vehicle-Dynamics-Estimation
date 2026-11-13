"""Research designs with explicitly corrected synthetic inputs, no truth feed."""

from dataclasses import replace
from math import sin, cos

import numpy as np
import pytest

from tests.test_excitation_gate_temporal import sample
from vde.bias_removal import Signal
from vde.excitation_gate import ExcitationConfig, TemporalExcitationConfig, ExcitationReason as T
from vde.excitation_richness import (
    InformationRichnessGate, LateralVelocity, NominalGeometry, RichnessConfig,
    RichnessReason as R, scaled_design,
)


@pytest.fixture
def settings():
    temporal = TemporalExcitationConfig(ExcitationConfig(.03, .03, .03, .03, .2, .02, 1e-9), 3, 7., .5, 1e-6)
    geometry = NominalGeometry(1.2, 1.5, 1.6)
    config = RichnessConfig(.1, 12, 4, 2., .03, .02, 1., 1., 50., 50., .1, .1, .1)
    return temporal, geometry, config


def observation(n, af=None, ar=None, yaw=.1, **kwargs):
    af = .03+.02*sin(n*1.3) if af is None else af
    ar = .025+.015*cos(n*1.7) if ar is None else ar
    frame = sample(n, **kwargs)
    frame = replace(frame, r_corr=replace(frame.r_corr, signal=Signal(yaw, True, frame.t)))
    vx, r = frame.v.signal.value, frame.r_corr.signal.value
    vy = 1.5*r-vx*ar
    delta = af+(vy+1.2*r)/vx
    frame = replace(frame, delta_road=replace(frame.delta_road, signal=Signal(delta, True, frame.t)))
    return frame, LateralVelocity(frame.frame_id, frame.m3_epoch, Signal(vy, True, frame.t))


def run(settings, count=8, af=None, ar=None):
    gate = InformationRichnessGate(*settings)
    outputs = [gate.update(*observation(n, af, ar)) for n in range(count)]
    return gate, outputs


def test_transient_opens_only_after_both_policies(settings):
    _, results = run(settings)
    assert [r.reason for r in results[:3]] == [T.DWELL_PENDING, T.DWELL_PENDING, R.WARMUP]
    assert results[-1].gate_open and results[-1].temporal.gate_open
    assert results[-1].strength > .1 and results[-1].variation > .1
    assert results[-1].frame_id.cycle_id == 7


def test_steady_full_rank_fails_separate_variation(settings):
    gate = InformationRichnessGate(*settings)
    # Linear equilibrium for theta=[50,50], vx=10, r=.2: ay=vx*r=2,
    # lf*Ff=lr*Fr and vy_dot=0. Not just a constant arbitrary design.
    af, ar = 1.5*2/(2.7*50), 1.2*2/(2.7*50)
    results = [gate.update(*observation(n, af=af, ar=ar, yaw=.2)) for n in range(8)]
    result = results[-1]
    assert result.temporal.gate_open and result.strength > .1 and result.singular_ratio > .1
    assert result.variation < 1e-12 and result.reason is R.VARIATION and not result.gate_open


@pytest.mark.parametrize("af,ar", [(0., 0.), (1e-5, 1e-5), (.04, 0.)])
def test_weak_direction_not_hidden_by_column_normalization(settings, af, ar):
    _, results = run(settings, af=af, ar=ar)
    assert results[-1].reason is R.WEAK
    # Equal repeated designs with NEW observation times cannot inflate strength.
    assert results[-1].strength == pytest.approx(results[0].strength)


def test_conditioning_distinct_from_strength(settings):
    temporal, geometry, config = settings
    config = replace(config, min_strength=1e-5)
    _, results = run((temporal, geometry, config), af=.04, ar=.0001)
    assert results[-1].strength > config.min_strength
    assert results[-1].singular_ratio < config.min_singular_ratio
    assert results[-1].reason is R.CONDITIONING


def test_design_equations_signs_and_scales(settings):
    _, geometry, config = settings
    b = scaled_design(10., -.1, .04, .2, geometry, config)
    af = .04-(-.1+1.2*.2)/10.
    ar = -(-.1-1.5*.2)/10.
    np.testing.assert_allclose(b, [[50*af, 50*ar], [50*1.2*af/1.6, -50*1.5*ar/1.6]])
    assert b[1, 0] > 0 and b[1, 1] < 0
    # Dimensional row/column scaling is fixed configuration.
    scaled = replace(config, ay_scale_mps2=2., cr_scale_n_per_rad_kg=25.)
    np.testing.assert_allclose(scaled_design(10., -.1, .04, .2, geometry, scaled),
                               b*np.array([[.5, .25], [1., .5]]))


def held(frame, vy, n):
    fid = replace(frame.frame_id, cycle_id=n)
    return (replace(frame, frame_id=fid, t=n*.01, m3=replace(frame.m3, frame_id=fid, t=n*.01)),
            replace(vy, frame_id=fid))


def test_held_observations_not_independent_and_expire(settings):
    temporal, geometry, config = settings
    temporal = replace(temporal, entry=replace(temporal.entry, v_max_age_s=1., delta_road_max_age_s=1.,
                                             r_corr_max_age_s=1., ay_corr_max_age_s=1.))
    gate = InformationRichnessGate(temporal, geometry, replace(config, window_s=.015, vy_max_age_s=1.))
    frame, vy = observation(0)
    first = gate.update(frame, vy)
    second = gate.update(*held(frame, vy, 1))
    assert first.observations == second.observations == 1 and not second.observation_added
    expired = gate.update(*held(frame, vy, 2))
    assert expired.observations == 0 and expired.reason is R.WARMUP


def test_one_held_channel_blocks_new_evidence(settings):
    gate = InformationRichnessGate(*settings)
    frame, vy = observation(0)
    gate.update(frame, vy)
    next_frame, next_vy = observation(1)
    result = gate.update(replace(next_frame, r_corr=frame.r_corr), next_vy)
    assert result.observations == 1 and not result.observation_added


@pytest.mark.parametrize("fault", ["vy_missing", "vy_invalid", "vy_future", "vy_stale", "vy_skew", "vy_identity",
                                  "missing_ay", "raw_ay", "invalid", "predict", "m3_missing"])
def test_invalid_closes_and_clears_prior_sufficient_window(settings, fault):
    gate, outputs = run(settings)
    assert outputs[-1].gate_open
    frame, vy = observation(8)
    if fault == "vy_missing":
        vy = None
    elif fault == "vy_invalid":
        vy = replace(vy, signal=replace(vy.signal, valid=False))
    elif fault in ("vy_future", "vy_stale", "vy_skew"):
        shift = {"vy_future": .01, "vy_stale": -.04, "vy_skew": -.025}[fault]
        vy = replace(vy, signal=replace(vy.signal, source_t=frame.t+shift))
    elif fault == "vy_identity":
        vy = replace(vy, m3_epoch=1)
    elif fault == "missing_ay":
        frame = replace(frame, ay_corr=None)
    elif fault == "raw_ay":
        from vde.excitation_gate import InputStatus
        frame = replace(frame, ay_corr=replace(frame.ay_corr, status=InputStatus.RAW))
    elif fault == "invalid":
        frame = replace(frame, v=None)
    elif fault == "predict":
        from vde.state_estimator import EKFHealth
        frame = replace(frame, m3=replace(frame.m3, health=EKFHealth.PREDICT_ONLY))
    elif fault == "m3_missing":
        frame = replace(frame, m3=None)
    result = gate.update(frame, vy)
    assert not result.gate_open and result.observations == 0
    assert not gate.update(*observation(9)).gate_open
    assert gate.update(*observation(13)).observations == 0  # skipped cycle clears again


@pytest.mark.parametrize("change", [dict(session="new"), dict(sensor_epoch=1), dict(m3_epoch=1), dict(t=.2)])
def test_reset_and_fresh_recovery(settings, change):
    gate, outputs = run(settings)
    assert outputs[-1].gate_open
    result = gate.update(*observation(8, **change))
    assert not result.gate_open and result.observations == 0
    for n in range(9, 14):
        args = dict(change)
        if "t" in args:
            args["t"] = .2+(n-8)*.01
        result = gate.update(*observation(n, **args))
    assert result.gate_open


def test_pending_cannot_authorize_even_with_passing_window(settings):
    temporal, geometry, config = settings
    gate = InformationRichnessGate(replace(temporal, entry_dwell_frames=8), geometry, config)
    results = [gate.update(*observation(n)) for n in range(8)]
    assert results[6].window_reason is R.OPEN
    assert results[6].reason is T.DWELL_PENDING and not results[6].gate_open
    assert results[7].gate_open


def test_low_speed_guard_and_bounded_capacity(settings):
    temporal, geometry, config = settings
    gate = InformationRichnessGate(temporal, geometry, replace(config, min_speed_mps=11.))
    assert gate.update(*observation(0)).reason is R.LOW_SPEED
    gate, results = run(settings, count=100)
    assert results[-1].observations <= config.capacity
    assert results[-1].t-results[-1].oldest_source_t <= config.window_s


def test_source_changes_without_fresh_timestamp_invalid(settings):
    gate = InformationRichnessGate(*settings)
    frame, vy = observation(0)
    gate.update(frame, vy)
    frame, vy = held(frame, vy, 1)
    vy = replace(vy, signal=replace(vy.signal, value=vy.signal.value+.01))
    assert gate.update(frame, vy).reason is R.SOURCE_DISCONTINUITY


def test_straight_driving_below_ay_threshold(settings):
    gate = InformationRichnessGate(*settings)
    for n in range(10):
        result = gate.update(*observation(n, af=0., ar=0., ay=0.))
        assert result.reason is T.AY_THRESHOLD and result.observations == 0


def test_small_angle_signs_match_repository_dynamics(settings):
    from vde.state_estimator import NominalVehicleParameters, bicycle_dynamics
    _, geometry, config = settings
    p = NominalVehicleParameters(1000., 1600., 1.2, 1.5, 50000., 60000., 16.)
    vx, vy, delta, r = 10., .0001, .00003, .00001
    derivative, _, _ = bicycle_dynamics(np.array([vy, r, 0.]), vx, delta, p)
    predicted = scaled_design(vx, vy, delta, r, geometry, config) @ np.array([1., 1.2])
    np.testing.assert_allclose(predicted, [derivative[0]+vx*r, derivative[1]], atol=1e-10)


@pytest.mark.parametrize("cycle", [7, 6, 9])
def test_cycle_discontinuities_clear_evidence(settings, cycle):
    gate, _ = run(settings)
    result = gate.update(*observation(cycle))
    assert result.reason is T.CYCLE_DISCONTINUITY and result.observations == 0
    assert not result.gate_open


def test_numeric_failure_fails_closed(settings):
    temporal, geometry, config = settings
    config = replace(config, cf_scale_n_per_rad_kg=1e308)
    gate = InformationRichnessGate(temporal, geometry, config)
    result = gate.update(*observation(0, af=10.))
    assert result.reason is R.NUMERIC_FAILURE and result.observations == 0


@pytest.mark.parametrize("field", ["lf_m", "lr_m", "rho_m2"])
def test_bad_geometry(settings, field):
    with pytest.raises(ValueError):
        replace(settings[1], **{field: 0.})


@pytest.mark.parametrize("field,value", [("min_observations", 13), ("capacity", True), ("window_s", 0.),
                                         ("min_strength", float("nan")), ("ay_scale_mps2", 0.),
                                         ("min_singular_ratio", 1.1), ("cr_scale_n_per_rad_kg", -1.)])
def test_bad_config(settings, field, value):
    with pytest.raises(ValueError):
        replace(settings[2], **{field: value})
