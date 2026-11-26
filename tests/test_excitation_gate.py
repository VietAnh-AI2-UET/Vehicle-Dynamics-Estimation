"""Synthetic, explicitly corrected M5 inputs; no GT or pipeline adapter."""

from dataclasses import replace

import pytest

from vde.bias_feedback import FrameId
from vde.bias_removal import Signal
from vde.excitation_gate import (
    Correction, ExcitationConfig, ExcitationFrame, ExcitationReason as R,
    GateInput, InputStatus as S, M3Validity, evaluate_excitation,
)
from vde.state_estimator import EKFHealth


@pytest.fixture
def config():
    # Synthetic choices: sensor age <= 30 ms, correction evidence <= 200 ms,
    # channel skew <= 20 ms. Binary-exact times below avoid boundary roundoff.
    return ExcitationConfig(.03, .03, .03, .03, .2, .02, 1e-9)


@pytest.fixture
def frame():
    fid = FrameId("m5-synthetic", 0, 100)
    # The offsets were ALREADY removed. Zero is an approved known value.
    correction = Correction(True, 0., 1.)
    return ExcitationFrame(
        fid, 0, 1., GateInput(Signal(10., True, 1.), S.NORMALIZED),
        GateInput(Signal(.02, True, 1.), S.NORMALIZED),
        GateInput(Signal(.1, True, 1.), S.YAW_BIAS_REMOVED, correction),
        GateInput(Signal(2., True, 1.), S.BANK_AND_BIAS_REMOVED, correction),
        M3Validity(fid, 0, 1., EKFHealth.TRACKING, True, True),
    )


def signal_change(frame, name, **changes):
    item = getattr(frame, name)
    return replace(frame, **{name: replace(item, signal=replace(item.signal, **changes))})


def correction_change(frame, name, **changes):
    item = getattr(frame, name)
    return replace(frame, **{name: replace(item, correction=replace(item.correction, **changes))})


@pytest.mark.parametrize("speed,ay,reason", [
    (8.001, 1.001, R.OPEN), (8., 2., R.SPEED_THRESHOLD),
    (10., 1., R.AY_THRESHOLD), (7.9, 2., R.SPEED_THRESHOLD),
    (10., .9, R.AY_THRESHOLD), (10., -2., R.AY_THRESHOLD),
    (10., -1., R.AY_THRESHOLD), (10., 0., R.AY_THRESHOLD),
])
def test_signed_strict_thresholds(frame, config, speed, ay, reason):
    frame = signal_change(signal_change(frame, "v", value=speed), "ay_corr", value=ay)
    result = evaluate_excitation(frame, config)
    assert result.reason is reason
    assert result.gate_open is (reason is R.OPEN)
    assert result.speed_exceeded is (speed > 8.)
    assert result.ay_exceeded is (ay > 1.)


def test_nondefault_thresholds(frame, config):
    custom = replace(config, speed_threshold_mps=11., ay_threshold_mps2=3.)
    assert evaluate_excitation(frame, custom).reason is R.SPEED_THRESHOLD
    frame = signal_change(frame, "v", value=12.)
    assert evaluate_excitation(frame, custom).reason is R.AY_THRESHOLD
    frame = signal_change(frame, "ay_corr", value=3.1)
    assert evaluate_excitation(frame, custom).gate_open


def test_approved_zero_and_supplied_corrected_values_unchanged(frame, config):
    assert evaluate_excitation(frame, config).gate_open
    # Offset metadata is not subtracted a second time, even when nonzero.
    changed = correction_change(frame, "ay_corr", offset=5.)
    changed = correction_change(changed, "r_corr", offset=.3)
    assert evaluate_excitation(changed, config).gate_open
    assert changed.r_corr.signal.value == .1
    assert changed.ay_corr.signal.value == 2.


@pytest.mark.parametrize("name", ["r_corr", "ay_corr"])
@pytest.mark.parametrize("change,reason", [
    ({"approved": False}, R.CORRECTION_UNAVAILABLE),
    ({"information_t": .7}, R.CORRECTION_EXPIRED),
    ({"information_t": 1.01}, R.CORRECTION_FUTURE),
    ({"information_t": None}, R.CORRECTION_INVALID),
    ({"information_t": float("nan")}, R.CORRECTION_INVALID),
    ({"offset": None}, R.CORRECTION_INVALID),
    ({"offset": float("inf")}, R.CORRECTION_INVALID),
])
def test_correction_metadata(frame, config, name, change, reason):
    result = evaluate_excitation(correction_change(frame, name, **change), config)
    assert not result.gate_open and result.reason is reason
    assert result.blocking_input == name


@pytest.mark.parametrize("name", ["r_corr", "ay_corr"])
def test_missing_correction(frame, config, name):
    item = replace(getattr(frame, name), correction=None)
    result = evaluate_excitation(replace(frame, **{name: item}), config)
    assert result.reason is R.CORRECTION_UNAVAILABLE


@pytest.mark.parametrize("status", [S.RAW, S.NORMALIZED, S.YAW_BIAS_REMOVED])
def test_healthy_raw_ay_is_not_fr_c4(frame, config, status):
    frame = replace(frame, ay_corr=replace(frame.ay_corr, status=status))
    result = evaluate_excitation(frame, config)
    assert result.reason is R.INPUT_STATUS and result.blocking_input == "ay_corr"


@pytest.mark.parametrize("name", ["v", "delta_road", "r_corr", "ay_corr"])
@pytest.mark.parametrize("change,reason", [
    ({"value": None}, R.MISSING_INPUT), ({"source_t": None}, R.MISSING_INPUT),
    ({"valid": False}, R.INVALID_INPUT), ({"value": float("nan")}, R.NON_FINITE),
    ({"value": float("inf")}, R.NON_FINITE), ({"value": -float("inf")}, R.NON_FINITE),
    ({"value": True}, R.NON_FINITE), ({"source_t": float("nan")}, R.NON_FINITE),
    ({"source_t": 1.01}, R.FUTURE_SAMPLE), ({"source_t": .96}, R.STALE_INPUT),
])
def test_measurement_checks(frame, config, name, change, reason):
    result = evaluate_excitation(signal_change(frame, name, **change), config)
    assert not result.gate_open and result.reason is reason
    assert result.blocking_input == name
    assert result.speed_exceeded is result.ay_exceeded is None


@pytest.mark.parametrize("name", ["v", "delta_road", "r_corr", "ay_corr"])
@pytest.mark.parametrize("missing_signal", [False, True])
def test_missing_channels(frame, config, name, missing_signal):
    value = replace(getattr(frame, name), signal=None) if missing_signal else None
    assert evaluate_excitation(replace(frame, **{name: value}), config).reason is R.MISSING_INPUT


def test_skew_and_diagnostics(frame, config):
    frame = signal_change(frame, "delta_road", source_t=.975)
    result = evaluate_excitation(frame, config)
    assert result.reason is R.EXCESSIVE_SKEW and result.blocking_input == "signals"
    assert result.skew_s == pytest.approx(.025)
    assert result.inputs[1].age_s == pytest.approx(.025)
    assert result.inputs[1].max_age_s == .03
    assert result.inputs[1].status is S.NORMALIZED
    assert result.inputs[3].correction_age_s == 0.


def test_age_skew_correction_boundaries_inclusive(frame, config):
    config = replace(config, v_max_age_s=.03125, max_skew_s=.03125,
                     correction_max_age_s=.125)
    frame = signal_change(frame, "v", source_t=.96875)
    frame = correction_change(frame, "ay_corr", information_t=.875)
    assert evaluate_excitation(frame, config).gate_open


def test_stale_held_sample_on_later_cycle(frame, config):
    assert evaluate_excitation(frame, config).gate_open
    fid = replace(frame.frame_id, cycle_id=104)
    held = replace(frame, frame_id=fid, t=1.04,
                   m3=replace(frame.m3, frame_id=fid, t=1.04))
    result = evaluate_excitation(held, config)
    assert result.reason is R.STALE_INPUT and not result.gate_open
    assert held.v.signal.source_t == 1.


@pytest.mark.parametrize("changes,reason", [
    ({"lateral_valid": False}, R.M3_INVALID), ({"yaw_bias_valid": False}, R.M3_INVALID),
    ({"health": EKFHealth.PREDICT_ONLY}, R.M3_PREDICT_ONLY),
    ({"health": EKFHealth.INITIALIZING}, R.M3_INVALID),
    ({"health": EKFHealth.UNSUPPORTED}, R.M3_INVALID),
    ({"health": EKFHealth.NUMERICAL_FAILURE}, R.M3_INVALID),
    ({"health": EKFHealth.LOW_SPEED}, R.M3_INVALID),
    ({"t": .99}, R.M3_FRAME_MISMATCH), ({"t": float("nan")}, R.M3_FRAME_MISMATCH),
    ({"m3_epoch": 1}, R.M3_FRAME_MISMATCH),
    ({"frame_id": FrameId("other-session", 0, 100)}, R.M3_FRAME_MISMATCH),
    ({"frame_id": FrameId("m5-synthetic", 1, 100)}, R.M3_FRAME_MISMATCH),
    ({"frame_id": FrameId("m5-synthetic", 0, 99)}, R.M3_FRAME_MISMATCH),
])
def test_m3_validity(frame, config, changes, reason):
    assert evaluate_excitation(replace(frame, m3=replace(frame.m3, **changes)), config).reason is reason


def test_missing_m3(frame, config):
    assert evaluate_excitation(replace(frame, m3=None), config).reason is R.M3_UNAVAILABLE


def test_open_then_invalid_next_frame(frame, config):
    assert evaluate_excitation(frame, config).gate_open
    fid = replace(frame.frame_id, cycle_id=101)
    next_frame = replace(frame, frame_id=fid, t=1.01,
                         m3=replace(frame.m3, frame_id=fid, t=1.01))
    next_frame = signal_change(next_frame, "ay_corr", valid=False)
    result = evaluate_excitation(next_frame, config)
    assert not result.gate_open and result.reason is R.INVALID_INPUT


def test_precedence(frame, config):
    broken = signal_change(frame, "v", value=0.)
    broken = replace(broken, m3=None, r_corr=replace(frame.r_corr, correction=None))
    broken = signal_change(broken, "ay_corr", valid=False)
    broken = signal_change(broken, "delta_road", source_t=.9)
    broken = replace(broken, v=None)
    assert evaluate_excitation(broken, config).reason is R.MISSING_INPUT
    broken = replace(broken, v=frame.v)
    assert evaluate_excitation(broken, config).reason is R.STALE_INPUT
    broken = replace(broken, delta_road=frame.delta_road)
    assert evaluate_excitation(broken, config).reason is R.INVALID_INPUT
    broken = replace(broken, ay_corr=frame.ay_corr)
    broken = signal_change(broken, "v", source_t=.975)
    assert evaluate_excitation(broken, config).reason is R.EXCESSIVE_SKEW
    broken = replace(broken, v=frame.v)
    assert evaluate_excitation(broken, config).reason is R.CORRECTION_UNAVAILABLE
    broken = replace(broken, r_corr=frame.r_corr)
    assert evaluate_excitation(broken, config).reason is R.M3_UNAVAILABLE
    broken = replace(broken, m3=frame.m3)
    broken = signal_change(signal_change(broken, "v", value=8.), "ay_corr", value=1.)
    assert evaluate_excitation(broken, config).reason is R.SPEED_THRESHOLD
    broken = signal_change(broken, "v", value=10.)
    assert evaluate_excitation(broken, config).reason is R.AY_THRESHOLD
    assert evaluate_excitation(replace(broken, t=float("nan")), config).reason is R.INVALID_FRAME


@pytest.mark.parametrize("name", list(ExcitationConfig.__dataclass_fields__))
@pytest.mark.parametrize("value", [-1., float("nan"), float("inf"), True])
def test_bad_configuration(config, name, value):
    with pytest.raises(ValueError):
        replace(config, **{name: value})


def test_timestamp_tolerance_cannot_hide_adjacent_cycle(config):
    with pytest.raises(ValueError):
        replace(config, timestamp_tolerance_s=.005)
