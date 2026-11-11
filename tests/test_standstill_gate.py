"""Deterministic gate tests; all thresholds below are test-only choices."""

from dataclasses import replace
from math import radians
import random

import pytest

from vde.bias_removal import (
    GateReason, GateSample, GateState, Signal, StandstillGate,
    StandstillGateConfig, WheelProfile,
)


@pytest.fixture
def config():
    return StandstillGateConfig(
        wheel_profile=WheelProfile.REQUIRED_ALL,
        vehicle_enter_mps=0.05, vehicle_exit_mps=0.10,
        wheel_enter_mps=0.04, wheel_exit_mps=0.08,
        entry_dwell_s=0.05, max_step_s=0.025,
        standstill_max_age_s=0.025, speed_max_age_s=0.025,
        yaw_max_age_s=0.015, yaw_window_samples=5,
        yaw_min_samples=5, yaw_min_span_s=0.04,
        yaw_max_range_radps=0.002, yaw_max_slope_radps2=0.05,
    )


def sample(i, *, v=0.0, yaw=0.0, standstill=True, wheels=(0.0,) * 4,
           source_t=None):
    t = round(i * 0.01, 8)
    ts = t if source_t is None else source_t
    return GateSample(t, Signal(standstill, True, ts), Signal(v, True, ts),
                      Signal(yaw, True, t),
                      None if wheels is None else tuple(Signal(w, True, ts) for w in wheels))


def open_gate(config):
    gate = StandstillGate(config)
    for i in range(10):
        result = gate.update(sample(i))
    assert result.qualified
    return gate


def test_stable_standstill_and_exact_dwell(config):
    gate = StandstillGate(config)
    results = [gate.update(sample(i)) for i in range(11)]
    assert all(r.reason is GateReason.YAW_WARMUP for r in results[:4])
    assert results[4].reason is GateReason.ENTRY_DWELL
    assert results[8].dwell_s == pytest.approx(0.04)
    assert not results[8].qualified
    assert results[9].state is GateState.OPEN
    assert results[9].dwell_s == pytest.approx(0.05)
    assert results[10].qualified


@pytest.mark.parametrize("speed", [2.0, -2.0])
def test_moving_startup_and_flag_contradiction(config, speed):
    gate = StandstillGate(config)
    for i in range(20):
        result = gate.update(sample(i, v=speed))
        assert result.reason is GateReason.VEHICLE_MOTION
        assert not result.qualified
        assert result.yaw_samples == 0


def test_false_flag_closes_immediately_and_restarts_dwell(config):
    gate = open_gate(config)
    result = gate.update(sample(10, standstill=False))
    assert result.reason is GateReason.STANDSTILL_FALSE
    assert not result.qualified
    assert gate.update(sample(11)).reason is GateReason.YAW_WARMUP


@pytest.mark.parametrize("wheel", range(4))
def test_each_wheel_can_contradict_standstill(config, wheel):
    gate = open_gate(config)
    wheels = [0.0] * 4
    wheels[wheel] = -0.2
    result = gate.update(sample(10, wheels=wheels))
    assert result.reason is GateReason.WHEEL_MOTION
    assert result.signal == ("v_fl", "v_fr", "v_rl", "v_rr")[wheel]
    assert not result.qualified


def test_vehicle_hysteresis_requires_low_entry_and_closes_on_motion(config):
    gate = StandstillGate(config)
    assert gate.update(sample(0, v=0.075)).reason is GateReason.ENTRY_SPEED
    gate.reset()
    for i in range(10):
        gate.update(sample(i))
    assert gate.update(sample(10, v=0.075)).qualified
    assert gate.update(sample(11, v=0.10)).qualified
    result = gate.update(sample(12, v=0.101))
    assert result.reason is GateReason.VEHICLE_MOTION
    assert gate.update(sample(13, v=0.075)).reason is GateReason.ENTRY_SPEED


def test_wheel_hysteresis_and_entry_boundary(config):
    gate = StandstillGate(config)
    for i in range(10):
        gate.update(sample(i, v=0.05, wheels=(0.04,) * 4))
    assert gate.result.qualified
    assert gate.update(sample(10, wheels=(0.08,) * 4)).qualified
    assert not gate.update(sample(11, wheels=(0.081,) * 4)).qualified
    assert gate.update(sample(12, wheels=(0.06,) * 4)).reason is GateReason.ENTRY_SPEED


def test_entry_dwell_chatter(config):
    gate = StandstillGate(config)
    for i in range(100):
        result = gate.update(sample(i, standstill=i % 8 != 7))
        assert not result.qualified
    for i in range(100, 110):
        result = gate.update(sample(i))
    assert result.qualified


@pytest.mark.parametrize("channel", ["standstill", "v", "r"])
@pytest.mark.parametrize("fault,reason", [
    ("absent", GateReason.MISSING), ("value_missing", GateReason.MISSING),
    ("metadata_missing", GateReason.MISSING), ("invalid", GateReason.INVALID),
    ("stale", GateReason.STALE), ("future", GateReason.FUTURE_SOURCE_TIME),
])
def test_required_evidence_faults(config, channel, fault, reason):
    gate = open_gate(config)
    current = sample(10)
    signal = getattr(current, channel)
    broken = {
        "absent": None, "value_missing": replace(signal, value=None),
        "metadata_missing": replace(signal, source_t=None),
        "invalid": replace(signal, valid=False),
        "stale": replace(signal, source_t=0.0),
        "future": replace(signal, source_t=0.11),
    }[fault]
    result = gate.update(replace(current, **{channel: broken}))
    assert result.reason is reason
    assert result.signal == channel
    assert result.state is GateState.CLOSED
    assert result.yaw_samples == 0


@pytest.mark.parametrize("channel", ["v", "r"])
@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_measurements(config, channel, value):
    gate = open_gate(config)
    current = sample(10)
    result = gate.update(replace(current, **{channel: replace(getattr(current, channel), value=value)}))
    assert result.reason is GateReason.NON_FINITE
    assert not result.qualified


@pytest.mark.parametrize("value", [0, 1, float("nan"), "true"])
def test_standstill_must_be_decoded_bool(config, value):
    assert StandstillGate(config).update(sample(0, standstill=value)).reason is GateReason.INVALID


def test_wheel_profiles_and_partial_data(config):
    assert StandstillGate(config).update(sample(0, wheels=None)).reason is GateReason.MISSING
    optional = StandstillGate(replace(config, wheel_profile=WheelProfile.OPTIONAL_ALL))
    for i in range(10):
        optional.update(sample(i, wheels=None))
    assert optional.result.qualified
    assert optional.update(sample(10, wheels=(0, 0, 0, 1))).reason is GateReason.WHEEL_MOTION
    assert optional.update(sample(11, wheels=(0, 0))).reason is GateReason.INVALID
    partial = replace(sample(12), wheels=(Signal(0, True, 0.12), None, None, None))
    assert optional.update(partial).reason is GateReason.MISSING


@pytest.mark.parametrize("fault,reason", [
    (Signal(0, False, 0.1), GateReason.INVALID),
    (Signal(0, True, 0.0), GateReason.STALE),
    (Signal(float("nan"), True, 0.1), GateReason.NON_FINITE),
])
def test_optional_supplied_wheels_must_be_healthy(config, fault, reason):
    gate = StandstillGate(replace(config, wheel_profile=WheelProfile.OPTIONAL_ALL))
    current = sample(10)
    result = gate.update(replace(current, wheels=(fault,) + current.wheels[1:]))
    assert result.reason is reason


@pytest.mark.parametrize("bad_t", [0.09, 0.08])
def test_nonmonotonic_time_and_recovery(config, bad_t):
    gate = open_gate(config)
    assert gate.update(replace(sample(10), t=bad_t)).reason is GateReason.TIME_NON_MONOTONIC
    assert gate.update(sample(9)).reason is GateReason.TIME_NON_MONOTONIC
    for i in range(10, 20):
        result = gate.update(sample(i))
    assert result.qualified


def test_gap_discards_evidence_and_rebases(config):
    gate = open_gate(config)
    assert gate.update(sample(20)).reason is GateReason.TIME_GAP
    for i in range(21, 31):
        gate.update(sample(i))
    assert gate.result.qualified


@pytest.mark.parametrize("bad_t", [float("nan"), float("inf")])
def test_nonfinite_grid_time(config, bad_t):
    gate = open_gate(config)
    assert gate.update(replace(sample(10), t=bad_t)).reason is GateReason.NON_FINITE
    assert not gate.result.qualified


def test_unrepresentable_integer_is_rejected_without_overflow(config):
    gate = StandstillGate(config)
    assert gate.update(sample(0, yaw=10 ** 400)).reason is GateReason.NON_FINITE


def test_constant_nonzero_yaw_bias_is_allowed(config):
    gate = StandstillGate(config)
    for i in range(30):
        result = gate.update(sample(i, yaw=radians(0.3)))
    assert result.qualified
    assert result.yaw_range_radps == 0
    assert result.yaw_slope_radps2 == 0


def test_seeded_noisy_yaw_is_allowed(config):
    rng = random.Random(17)
    gate = StandstillGate(config)
    for i in range(100):
        result = gate.update(sample(i, yaw=radians(0.3) + rng.uniform(-0.0001, 0.0001)))
        if i >= 9:
            assert result.qualified


def test_yaw_stability_is_offset_invariant(config):
    rng = random.Random(23)
    zero, biased = StandstillGate(config), StandstillGate(config)
    for i in range(100):
        noise = rng.uniform(-0.0001, 0.0001)
        a = zero.update(sample(i, yaw=noise))
        b = biased.update(sample(i, yaw=noise + radians(0.3)))
        assert (a.state, a.reason, a.qualified) == (b.state, b.reason, b.qualified)


def test_finite_extremes_cannot_create_false_yaw_qualification(config):
    gate = StandstillGate(config)
    for i in range(5):
        result = gate.update(sample(i, yaw=1e308 if i % 2 else -1e308))
    assert result.reason is GateReason.NON_FINITE
    assert not result.qualified


def test_speed_chatter_restarts_qualification(config):
    gate = StandstillGate(config)
    for i in range(80):
        result = gate.update(sample(i, v=0.06 if i % 8 == 7 else 0.0))
        assert not result.qualified
    for i in range(80, 90):
        gate.update(sample(i))
    assert gate.result.qualified


def test_source_metadata_nonfinite_and_exact_age_boundary(config):
    gate = StandstillGate(config)
    broken = replace(sample(0), r=Signal(0.0, True, float("nan")))
    assert gate.update(broken).reason is GateReason.NON_FINITE
    gate.reset()
    current = sample(10)
    current = replace(current, standstill=Signal(True, True, 0.075))
    assert gate.update(current).reason is GateReason.YAW_WARMUP


def test_zero_dwell_still_requires_yaw_window(config):
    gate = StandstillGate(replace(config, entry_dwell_s=0.0))
    for i in range(4):
        assert not gate.update(sample(i)).qualified
    assert gate.update(sample(4)).qualified


@pytest.mark.parametrize("kind", ["oscillation", "trend"])
def test_unstable_yaw_closes_and_recovers(config, kind):
    if kind == "trend":
        config = replace(config, yaw_max_range_radps=1.0, yaw_max_slope_radps2=0.01)
    gate = open_gate(config)
    for i in range(10, 20):
        yaw = (0.01 if i % 2 else -0.01) if kind == "oscillation" else 0.001 * (i - 9)
        result = gate.update(sample(i, yaw=yaw))
    assert result.reason is GateReason.YAW_UNSTABLE
    assert not result.qualified
    for i in range(20, 35):
        gate.update(sample(i))
    assert gate.result.qualified


def test_reset_accepts_new_clock_origin(config):
    gate = open_gate(config)
    assert gate.reset().reason is GateReason.RESET
    assert gate.result.yaw_samples == 0
    for i in range(10):
        result = gate.update(sample(i))
    assert result.qualified


def test_50hz_metadata_on_100hz_grid(config):
    gate = StandstillGate(config)
    for i in range(30):
        source_t = round((i // 2) * 0.02, 8)
        result = gate.update(sample(i, source_t=source_t))
        if i >= 9:
            assert result.qualified
    assert gate.update(sample(30, source_t=0.28)).qualified
    assert gate.update(sample(31, source_t=0.28)).reason is GateReason.STALE


def test_held_yaw_does_not_inflate_window_count(config):
    gate = StandstillGate(replace(config, yaw_max_age_s=0.1))
    for i in range(10):
        result = gate.update(replace(sample(i), r=Signal(0.0, True, 0.0)))
    assert result.yaw_samples == 1
    assert result.reason is GateReason.YAW_WARMUP


def test_source_regression_or_changed_held_value_rejected(config):
    for r in (Signal(0.0, True, 0.085), Signal(0.001, True, 0.09)):
        gate = open_gate(config)
        assert gate.update(replace(sample(10), r=r)).reason is GateReason.SOURCE_DISCONTINUITY


def test_causality_prefix_and_future_changes(config):
    prefix = [sample(i) for i in range(15)]
    future_a = [sample(i, v=5) for i in range(15, 25)]
    future_b = [sample(i, yaw=0.2) for i in range(15, 25)]
    def run(stream):
        gate = StandstillGate(config)
        return [gate.update(s) for s in stream]
    assert run(prefix) == run(prefix + future_a)[:len(prefix)]
    assert run(prefix) == run(prefix + future_b)[:len(prefix)]


def test_bounded_retained_state(config):
    gate = StandstillGate(config)
    for i in range(10000):
        result = gate.update(sample(i))
        assert result.yaw_samples <= config.yaw_window_samples
    assert gate._yaw.maxlen == config.yaw_window_samples
    assert len(gate._sources) == 7
    assert set(vars(gate)) == {"config", "_yaw", "_sources", "_last_t", "_entry_t", "_result"}


@pytest.mark.parametrize("change", [
    {"vehicle_enter_mps": 0.1}, {"wheel_exit_mps": 0.04},
    {"entry_dwell_s": -1}, {"yaw_window_samples": 1},
    {"yaw_min_samples": 6}, {"yaw_min_samples": True},
    {"max_step_s": 0}, {"yaw_min_span_s": 0},
    {"yaw_max_range_radps": float("nan")}, {"wheel_profile": "required_all"},
])
def test_invalid_configuration(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)
