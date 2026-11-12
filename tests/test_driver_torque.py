"""M9-A declared synthetic components only; no M10, EPS model or truth input."""

from dataclasses import replace

import pytest

from vde.bias_removal import Signal
from vde.driver_torque import (
    BALANCE_EQUATION, POSITIVE_DIRECTION, TORQUE_REFERENCE, TORQUE_UNIT,
    DriverTorqueConfig, DriverTorqueEstimator, HandsOnState as H,
    TorqueDeclaration, TorqueFrame, TorqueInput, TorqueReason as R,
)


CHANNELS = ("T_sens", "T_EPS", "T_aligning")


@pytest.fixture
def config():
    # Experimental, NOT agreed calibration. Binary-exact timing/boundaries.
    return DriverTorqueConfig(.5, .25, 1 / 32, 1 / 64, 1 / 32)


def frame_at(t=1., torques=(1., .3, .1), clock_id="m9-a-fixture/epoch-0"):
    inputs = []
    for name, value in zip(CHANNELS, torques):
        declaration = TorqueDeclaration(
            TORQUE_UNIT, POSITIVE_DIRECTION, TORQUE_REFERENCE, BALANCE_EQUATION,
            clock_id, f"synthetic-fixture-v1/{name}",
        )
        inputs.append(TorqueInput(Signal(value, True, t), declaration, t))
    return TorqueFrame(t, clock_id, *inputs)


def change_signal(frame, name, **changes):
    item = getattr(frame, name)
    return replace(frame, **{name: replace(item, signal=replace(item.signal, **changes))})


def change_input(frame, name, **changes):
    return replace(frame, **{name: replace(getattr(frame, name), **changes)})


def change_declaration(frame, name, **changes):
    item = getattr(frame, name)
    return change_input(frame, name, declaration=replace(item.declaration, **changes))


def test_ac09_arithmetic_and_hands_on(config):
    result = DriverTorqueEstimator(config).step(frame_at())
    assert result.valid and result.reason is R.VALID
    assert result.driver_torque_nm == pytest.approx(.6)
    assert result.hands_on is True and result.hands_on_state is H.HANDS_ON
    assert result.override is None and result.blocking_input is None


@pytest.mark.parametrize("torques,expected", [
    ((.4, .3, .1), 0.),             # nonzero EPS/tyres cancel: hands off
    ((-1., -.3, -.1), -.6),         # mirror of AC-09: right torque
    ((.1, .6, .1), -.6),            # assist exceeds total: negative driver
    ((.1, .2, -.7), .6),            # signed restoring aligning contribution
    ((.6, 0., 0.), .6),             # explicitly supplied healthy zeros allowed
    ((0., 0., 0.), 0.),
])
def test_signed_components_and_hands_off(config, torques, expected):
    result = DriverTorqueEstimator(config).step(frame_at(torques=torques))
    assert result.valid and result.driver_torque_nm == pytest.approx(expected)
    assert result.hands_on is (abs(expected) >= config.entry_threshold_nm)
    assert result.override is None


@pytest.mark.parametrize("direction", [-1, 1])
def test_hysteresis_inclusive_boundaries_both_directions(config, direction):
    estimator = DriverTorqueEstimator(config)
    # Startup in band stays unknown; exact entry is ON, exact exit is OFF.
    torques = [.375, .25, .375, .5, .375, .25, .375, .5]
    expected = [H.UNKNOWN, H.HANDS_OFF, H.HANDS_OFF, H.HANDS_ON,
                H.HANDS_ON, H.HANDS_OFF, H.HANDS_OFF, H.HANDS_ON]
    for i, (torque, state) in enumerate(zip(torques, expected)):
        result = estimator.step(frame_at(1. + i / 64, (direction * torque, 0., 0.)))
        assert result.valid and result.hands_on_state is state
        assert result.history_reset is (i == 0)


@pytest.mark.parametrize("torque,state", [
    (.5 - 1e-9, H.UNKNOWN), (.5, H.HANDS_ON), (.5 + 1e-9, H.HANDS_ON),
    (.25 - 1e-9, H.HANDS_OFF), (.25, H.HANDS_OFF), (.25 + 1e-9, H.UNKNOWN),
])
def test_startup_neighbors(config, torque, state):
    result = DriverTorqueEstimator(config).step(frame_at(torques=(torque, 0., 0.)))
    assert result.valid and result.hands_on_state is state
    assert result.hands_on is (None if state is H.UNKNOWN else state is H.HANDS_ON)


def test_custom_thresholds(config):
    custom = replace(config, entry_threshold_nm=.75, exit_threshold_nm=.625)
    result = DriverTorqueEstimator(custom).step(frame_at())
    assert result.valid and result.hands_on is False


@pytest.mark.parametrize("name", CHANNELS)
@pytest.mark.parametrize("missing", ["input", "signal", "value", "source_t", "available_t"])
def test_missing_components_never_become_zero(config, name, missing):
    frame = frame_at()
    if missing == "input":
        frame = replace(frame, **{name: None})
    elif missing in ("signal", "available_t"):
        frame = change_input(frame, name, **{missing: None})
    else:
        frame = change_signal(frame, name, **{missing: None})
    result = DriverTorqueEstimator(config).step(frame)
    assert result.reason is R.MISSING_INPUT and result.blocking_input == name
    assert not result.valid and result.driver_torque_nm is None
    assert result.hands_on is None and result.override is None


@pytest.mark.parametrize("name", CHANNELS)
@pytest.mark.parametrize("changes,reason", [
    ({"valid": False}, R.INVALID_INPUT), ({"valid": None}, R.INVALID_INPUT),
    ({"valid": 1}, R.INVALID_INPUT), ({"value": float("nan")}, R.NON_FINITE),
    ({"value": float("inf")}, R.NON_FINITE), ({"value": -float("inf")}, R.NON_FINITE),
    ({"value": True}, R.NON_FINITE), ({"value": "1"}, R.NON_FINITE),
    ({"source_t": float("nan")}, R.NON_FINITE), ({"source_t": True}, R.NON_FINITE),
    ({"source_t": 1. + 1 / 128}, R.FUTURE_SAMPLE),
    ({"source_t": 1. - 1 / 16}, R.STALE_INPUT),
])
def test_invalid_or_stale_signal(config, name, changes, reason):
    result = DriverTorqueEstimator(config).step(change_signal(frame_at(), name, **changes))
    assert result.reason is reason and result.blocking_input == name
    assert not result.valid and result.driver_torque_nm is None
    assert result.hands_on_state is H.UNKNOWN and result.override is None


@pytest.mark.parametrize("name", CHANNELS)
@pytest.mark.parametrize("field,value,reason", [
    ("unit", None, R.UNDECLARED_INPUT), ("unit", "Nmm", R.INCOMPATIBLE_INPUT),
    ("positive_direction", "", R.UNDECLARED_INPUT),
    ("positive_direction", "handwheel_right", R.INCOMPATIBLE_INPUT),
    ("reference_point", None, R.UNDECLARED_INPUT),
    ("reference_point", "motor_shaft", R.INCOMPATIBLE_INPUT),
    ("reference_point", "road_wheel", R.INCOMPATIBLE_INPUT),
    ("balance_equation", "", R.UNDECLARED_INPUT),
    ("balance_equation", "torsion_bar_only", R.INCOMPATIBLE_INPUT),
    ("clock_id", " ", R.UNDECLARED_INPUT),
    ("clock_id", "other-clock", R.INCOMPATIBLE_INPUT),
    ("mapping_id", "", R.UNDECLARED_INPUT),
])
def test_declaration_required_and_compatible(config, name, field, value, reason):
    frame = change_declaration(frame_at(), name, **{field: value})
    result = DriverTorqueEstimator(config).step(frame)
    assert result.reason is reason and result.blocking_input == name
    assert not result.valid and result.hands_on is None


@pytest.mark.parametrize("name", CHANNELS)
def test_no_declaration(config, name):
    result = DriverTorqueEstimator(config).step(change_input(frame_at(), name, declaration=None))
    assert result.reason is R.UNDECLARED_INPUT and result.driver_torque_nm is None


@pytest.mark.parametrize("name", CHANNELS)
@pytest.mark.parametrize("available_t,reason", [
    (float("nan"), R.NON_FINITE), (True, R.NON_FINITE),
    (1. + 1 / 128, R.NOT_AVAILABLE), (1. - 1 / 128, R.INVALID_TIMING),
])
def test_availability_must_be_causal(config, name, available_t, reason):
    result = DriverTorqueEstimator(config).step(
        change_input(frame_at(), name, available_t=available_t))
    assert result.reason is reason and result.blocking_input == name
    assert not result.valid and result.hands_on is None


def test_delayed_but_available_component(config):
    frame = change_signal(frame_at(), "T_EPS", source_t=1. - 1 / 64)
    # Available only at current time: accepted at both skew/latency boundaries.
    assert DriverTorqueEstimator(config).step(frame).valid


def test_age_and_skew_limits_are_inclusive(config):
    frame = frame_at(t=1. - config.max_age_s)
    frame = replace(frame, t=1.)
    assert DriverTorqueEstimator(config).step(frame).valid
    assert DriverTorqueEstimator(config).step(replace(frame, t=1. + 1 / 1024)).reason is R.STALE_INPUT
    frame = change_signal(frame_at(), "T_EPS", source_t=1. - config.max_skew_s)
    assert DriverTorqueEstimator(config).step(frame).valid
    frame = change_signal(frame, "T_EPS", source_t=1. - config.max_skew_s - 1 / 1024)
    result = DriverTorqueEstimator(config).step(frame)
    assert result.reason is R.EXCESSIVE_SKEW and result.blocking_input == "components"
    assert result.driver_torque_nm is None and result.hands_on is None


def test_held_components_keep_source_time_and_eventually_expire(config):
    estimator = DriverTorqueEstimator(config)
    frame = frame_at()
    for i in range(4):
        result = estimator.step(replace(frame, t=1. + i / 64))
        assert result.valid is (i <= 2)
    assert result.reason is R.STALE_INPUT and result.hands_on is None


def test_invalidity_erases_on_history_and_recovers_without_assuming_off(config):
    estimator = DriverTorqueEstimator(config)
    assert estimator.step(frame_at()).hands_on is True
    result = estimator.step(replace(frame_at(t=1. + 1 / 64), T_aligning=None))
    assert result.history_reset and result.hands_on is None
    result = estimator.step(frame_at(1. + 2 / 64, (.375, 0., 0.)))
    assert result.valid and result.hands_on is None
    assert estimator.step(frame_at(1. + 3 / 64)).hands_on is True


@pytest.mark.parametrize("gap,expected", [(1 / 32, H.HANDS_ON), (1 / 16, H.UNKNOWN)])
def test_gap_resets_hysteresis_only_above_limit(config, gap, expected):
    estimator = DriverTorqueEstimator(config)
    estimator.step(frame_at())
    result = estimator.step(frame_at(1. + gap, (.375, 0., 0.)))
    assert result.valid and result.hands_on_state is expected
    assert result.history_reset is (expected is H.UNKNOWN)


@pytest.mark.parametrize("t", [1., .5])
def test_duplicate_and_backward_time_fail_without_rewinding_high_water(config, t):
    estimator = DriverTorqueEstimator(config)
    estimator.step(frame_at())
    for bad_t in (t, 1.):
        result = estimator.step(frame_at(bad_t))
        assert not result.valid and result.reason is R.TIME_NON_MONOTONIC
        assert result.hands_on is None
    assert estimator.step(frame_at(1. + 1 / 64)).hands_on is True


def test_explicit_reset_and_new_clock_start_unknown_in_band(config):
    estimator = DriverTorqueEstimator(config)
    estimator.step(frame_at())
    estimator.reset()
    assert estimator.step(frame_at(.5, (.375, 0., 0.))).hands_on is None
    assert estimator.step(frame_at(.5 + 1 / 64)).hands_on is True
    result = estimator.step(frame_at(0., (.375, 0., 0.), "new-run/epoch-0"))
    assert result.valid and result.history_reset and result.hands_on is None


def test_mapping_version_change_clears_history(config):
    estimator = DriverTorqueEstimator(config)
    estimator.step(frame_at())
    frame = change_declaration(frame_at(1. + 1 / 64, (.375, 0., 0.)),
                               "T_EPS", mapping_id="synthetic-fixture-v2/T_EPS")
    result = estimator.step(frame)
    assert result.valid and result.history_reset and result.hands_on is None


@pytest.mark.parametrize("changes", [
    {"t": float("nan")}, {"t": float("inf")}, {"t": True},
    {"clock_id": ""}, {"clock_id": None},
])
def test_invalid_frame(config, changes):
    result = DriverTorqueEstimator(config).step(replace(frame_at(), **changes))
    assert result.reason is R.INVALID_FRAME and result.driver_torque_nm is None
    assert result.hands_on is None


def test_arithmetic_overflow_is_invalid(config):
    result = DriverTorqueEstimator(config).step(frame_at(torques=(1e308, -1e308, 0.)))
    assert result.reason is R.NON_FINITE_RESULT and not result.valid
    assert result.driver_torque_nm is None and result.hands_on is None


@pytest.mark.parametrize("torque", [-100., 100.])
def test_large_hands_on_never_implies_override(config, torque):
    result = DriverTorqueEstimator(config).step(frame_at(torques=(torque, 0., 0.)))
    assert result.hands_on is True and result.override is None


@pytest.mark.parametrize("name", [
    "entry_threshold_nm", "exit_threshold_nm", "max_age_s", "max_skew_s", "max_step_s",
])
@pytest.mark.parametrize("value", [-1., float("nan"), float("inf"), True, None])
def test_bad_config_numeric_values(config, name, value):
    with pytest.raises(ValueError):
        replace(config, **{name: value})


@pytest.mark.parametrize("changes", [
    {"entry_threshold_nm": .25}, {"entry_threshold_nm": .125}, {"max_step_s": 0.},
])
def test_bad_config_ordering(config, changes):
    with pytest.raises(ValueError):
        replace(config, **changes)
