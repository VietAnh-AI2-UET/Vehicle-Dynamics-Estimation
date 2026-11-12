"""Explicitly corrected synthetic sequences; no runtime GT or replay."""

from dataclasses import replace

import pytest

from vde.bias_feedback import FrameId
from vde.bias_removal import Signal
from vde.excitation_gate import (
    Correction, ExcitationConfig, ExcitationFrame, ExcitationReason as R,
    GateInput, InputStatus as S, M3Validity, TemporalExcitationConfig,
    TemporalExcitationGate, evaluate_excitation,
)
from vde.state_estimator import EKFHealth


@pytest.fixture
def config():
    # Experimental: N=3 (20 ms span), exits 7 m/s and +0.5 m/s2,
    # cadence tolerance 1 us; sensor/correction/skew limits match M1 fixtures.
    entry = ExcitationConfig(.03, .03, .03, .03, .2, .02, 1e-9)
    return TemporalExcitationConfig(entry, 3, 7., .5, 1e-6)


def sample(cycle, *, t=None, speed=10., ay=2., session="synthetic",
           sensor_epoch=0, m3_epoch=0):
    t = cycle * .01 if t is None else t
    fid = FrameId(session, sensor_epoch, cycle)
    correction = Correction(True, 0., t)
    return ExcitationFrame(
        fid, m3_epoch, t,
        GateInput(Signal(speed, True, t), S.NORMALIZED),
        GateInput(Signal(.02, True, t), S.NORMALIZED),
        GateInput(Signal(.1, True, t), S.YAW_BIAS_REMOVED, correction),
        GateInput(Signal(ay, True, t), S.BANK_AND_BIAS_REMOVED, correction),
        M3Validity(fid, m3_epoch, t, EKFHealth.TRACKING, True, True),
    )


def opened(config):
    gate = TemporalExcitationGate(config)
    for cycle in range(3):
        result = gate.update(sample(cycle))
    assert result.gate_open
    return gate


def test_nth_frame_opens_and_diagnostics(config):
    gate = TemporalExcitationGate(config)
    results = [gate.update(sample(n)) for n in range(4)]
    assert [r.gate_open for r in results] == [False, False, True, True]
    assert [r.reason for r in results] == [R.DWELL_PENDING, R.DWELL_PENDING, R.OPEN, R.OPEN]
    assert [r.dwell_frames for r in results] == [1, 2, 3, 3]
    assert results[2].t - results[0].t == .02
    assert results[2].threshold_mode == "entry" and not results[2].was_open
    assert results[3].threshold_mode == "exit" and results[3].was_open
    assert results[3].speed_threshold_mps == 7.
    assert results[3].ay_threshold_mps2 == .5
    assert results[3].cycle_step == 1 and results[3].step_s == pytest.approx(.01)
    assert results[3].evaluation.frame_id == sample(3).frame_id
    assert results[3].frame_id == sample(3).frame_id and results[3].m3_epoch == 0
    assert results[3].required_dwell_frames == 3


def test_dwell_one_opens_first_frame(config):
    gate = TemporalExcitationGate(replace(config, entry_dwell_frames=1))
    assert gate.update(sample(0)).gate_open


@pytest.mark.parametrize("speed,ay,reason", [
    (8., 2., R.SPEED_THRESHOLD), (10., 1., R.AY_THRESHOLD),
    (7.5, .75, R.SPEED_THRESHOLD), (10., -2., R.AY_THRESHOLD),
])
def test_entry_interruption_clears_dwell(config, speed, ay, reason):
    gate = TemporalExcitationGate(config)
    assert gate.update(sample(0)).dwell_frames == 1
    assert gate.update(sample(1)).dwell_frames == 2
    interrupted = gate.update(sample(2, speed=speed, ay=ay))
    assert not interrupted.gate_open and interrupted.reason is reason
    assert interrupted.dwell_frames == 0
    results = [gate.update(sample(n)) for n in range(3, 6)]
    assert [r.gate_open for r in results] == [False, False, True]


def test_jitter_in_band_remains_open_without_requalifying(config):
    gate = opened(config)
    for n, speed, ay in [(3, 8., 1.), (4, 7.2, .6), (5, 8.1, 1.1), (6, 7.9, .9)]:
        frame = sample(n, speed=speed, ay=ay)
        result = gate.update(frame)
        assert result.gate_open and result.reason is R.OPEN
        assert result.was_open and result.dwell_frames == 3
        assert result.evaluation == evaluate_excitation(frame, config.exit_config())
    assert not evaluate_excitation(sample(6, speed=7.9, ay=.9), config.entry).gate_open


@pytest.mark.parametrize("speed,ay,reason", [
    (7., 2., R.SPEED_THRESHOLD), (6.9, 2., R.SPEED_THRESHOLD),
    (10., .5, R.AY_THRESHOLD), (10., .4, R.AY_THRESHOLD),
    (10., -.6, R.AY_THRESHOLD),
])
def test_exit_equality_or_below_closes_then_requires_entry_dwell(config, speed, ay, reason):
    gate = opened(config)
    result = gate.update(sample(3, speed=speed, ay=ay))
    assert not result.gate_open and result.reason is reason and result.dwell_frames == 0
    # Band values cannot start a new entry sequence.
    assert gate.update(sample(4, speed=7.5, ay=.75)).dwell_frames == 0
    assert [gate.update(sample(n)).gate_open for n in range(5, 8)] == [False, False, True]


@pytest.mark.parametrize("speed,ay,reason", [(8., 2., R.SPEED_THRESHOLD), (10., 1., R.AY_THRESHOLD)])
def test_equal_entry_exit_is_zero_hysteresis(config, speed, ay, reason):
    config = replace(config, exit_speed_threshold_mps=8., exit_ay_threshold_mps2=1.)
    gate = opened(config)
    result = gate.update(sample(3, speed=speed, ay=ay))
    assert not result.gate_open and result.reason is reason


def faulty(frame, fault):
    if fault == "missing":
        return replace(frame, v=None)
    if fault == "invalid":
        return replace(frame, delta_road=replace(frame.delta_road, signal=Signal(.02, False, frame.t)))
    if fault in ("nonfinite", "future", "stale", "skew"):
        value = float("nan") if fault == "nonfinite" else .02
        source = frame.t + {"nonfinite": 0., "future": .001, "stale": -.04, "skew": -.025}[fault]
        return replace(frame, delta_road=replace(frame.delta_road, signal=Signal(value, True, source)))
    if fault == "correction_missing":
        return replace(frame, r_corr=replace(frame.r_corr, correction=None))
    if fault == "correction_expired":
        return replace(frame, ay_corr=replace(frame.ay_corr, correction=Correction(True, 0., frame.t-.3)))
    if fault == "m3_missing":
        return replace(frame, m3=None)
    if fault == "m3_invalid":
        return replace(frame, m3=replace(frame.m3, lateral_valid=False))
    if fault == "predict_only":
        return replace(frame, m3=replace(frame.m3, health=EKFHealth.PREDICT_ONLY))
    if fault == "raw_ay":
        return replace(frame, ay_corr=replace(frame.ay_corr, status=S.RAW, correction=None))
    raise AssertionError(fault)


@pytest.mark.parametrize("prefix", [2, 3])
@pytest.mark.parametrize("fault,reason", [
    ("missing", R.MISSING_INPUT), ("invalid", R.INVALID_INPUT),
    ("nonfinite", R.NON_FINITE), ("future", R.FUTURE_SAMPLE),
    ("stale", R.STALE_INPUT), ("skew", R.EXCESSIVE_SKEW),
    ("correction_missing", R.CORRECTION_UNAVAILABLE),
    ("correction_expired", R.CORRECTION_EXPIRED),
    ("m3_missing", R.M3_UNAVAILABLE), ("m3_invalid", R.M3_INVALID),
    ("predict_only", R.M3_PREDICT_ONLY), ("raw_ay", R.INPUT_STATUS),
])
def test_fault_clears_pending_or_open_immediately(config, prefix, fault, reason):
    gate = TemporalExcitationGate(config)
    for n in range(prefix):
        gate.update(sample(n))
    result = gate.update(faulty(sample(prefix, speed=8., ay=1.), fault))
    assert not result.gate_open and result.reason is reason and result.dwell_frames == 0
    assert result.evaluation.reason is reason
    assert [gate.update(sample(n)).gate_open for n in range(prefix+1, prefix+4)] == [False, False, True]


@pytest.mark.parametrize("prefix", [2, 3])
@pytest.mark.parametrize("change", [dict(session="new"), dict(sensor_epoch=1), dict(m3_epoch=1)])
def test_incoming_identity_change_closes_even_without_m3(config, prefix, change):
    gate = TemporalExcitationGate(config)
    for n in range(prefix):
        gate.update(sample(n))
    changed = replace(sample(prefix, **change), m3=None)
    result = gate.update(changed)
    assert result.reason is R.IDENTITY_CHANGED and result.dwell_frames == 0
    assert not result.gate_open and result.evaluation.reason is R.M3_UNAVAILABLE
    assert result.frame_id == changed.frame_id and result.m3_epoch == changed.m3_epoch
    # Incoming identity, not the absent M3 summary, is the new anchor.
    results = [gate.update(sample(n, **change)) for n in range(prefix+1, prefix+4)]
    assert [r.gate_open for r in results] == [False, False, True]


@pytest.mark.parametrize("prefix", [2, 3])
@pytest.mark.parametrize("step", [0, -1, 2])
def test_duplicate_backward_skipped_cycles_close_and_reanchor(config, prefix, step):
    gate = TemporalExcitationGate(config)
    for n in range(100, 100+prefix):
        gate.update(sample(n))
    cycle = 100 + prefix - 1 + step
    result = gate.update(sample(cycle))
    assert result.reason is R.CYCLE_DISCONTINUITY and not result.gate_open
    assert result.cycle_step == step and result.dwell_frames == 0
    assert [gate.update(sample(n)).gate_open for n in range(cycle+1, cycle+4)] == [False, False, True]


@pytest.mark.parametrize("step_s", [0., -.01, .02, .010002, .009998])
def test_discontinuous_time_closes_and_next_sequence_uses_new_anchor(config, step_s):
    gate = opened(config)
    t = .02 + step_s
    result = gate.update(sample(3, t=t))
    assert result.reason is R.TIME_DISCONTINUITY and not result.gate_open
    assert result.step_s == pytest.approx(step_s)
    results = [gate.update(sample(3+n, t=t+n*.01)) for n in range(1, 4)]
    assert [r.gate_open for r in results] == [False, False, True]


def test_cadence_jitter_inside_tolerance(config):
    gate = TemporalExcitationGate(config)
    times = [0., .0100005, .0200001]
    assert [gate.update(sample(n, t=t)).gate_open for n, t in enumerate(times)] == [False, False, True]


def test_cadence_tolerance_equality_is_inclusive(config):
    tolerance = .0009765625
    gate = TemporalExcitationGate(replace(config, entry_dwell_frames=2, cadence_tolerance_s=tolerance))
    gate.update(sample(0))
    assert gate.update(sample(1, t=.01+tolerance)).gate_open


def test_explicit_reset_and_invalid_frame_clear_anchor(config):
    gate = opened(config)
    gate.reset()
    assert gate.update(sample(100, t=0.)).reason is R.DWELL_PENDING
    result = gate.update(replace(sample(101), t=float("nan")))
    assert result.reason is R.INVALID_FRAME and not result.gate_open and result.dwell_frames == 0
    # Malformed time cannot serve as anchor; next valid frame starts at 1.
    assert gate.update(sample(0)).dwell_frames == 1
    assert not gate.update(sample(1)).gate_open
    assert gate.update(sample(2)).gate_open


def test_continuity_reason_precedence(config):
    gate = opened(config)
    frame = faulty(sample(1, session="new", t=.9), "raw_ay")
    result = gate.update(frame)
    assert result.reason is R.IDENTITY_CHANGED
    assert result.evaluation.reason is R.INPUT_STATUS
    frame = faulty(sample(1, session="new", t=.9), "raw_ay")
    assert gate.update(frame).reason is R.CYCLE_DISCONTINUITY
    frame = faulty(sample(2, session="new", t=.9), "raw_ay")
    assert gate.update(frame).reason is R.TIME_DISCONTINUITY


@pytest.mark.parametrize("field,value", [
    ("entry_dwell_frames", 0), ("entry_dwell_frames", -1),
    ("entry_dwell_frames", 1.5), ("entry_dwell_frames", True),
    ("exit_speed_threshold_mps", 8.1), ("exit_ay_threshold_mps2", 1.1),
    ("exit_speed_threshold_mps", -1.), ("exit_ay_threshold_mps2", float("nan")),
    ("exit_speed_threshold_mps", float("inf")), ("exit_ay_threshold_mps2", True),
    ("cadence_tolerance_s", -.1), ("cadence_tolerance_s", .005),
    ("cadence_tolerance_s", float("nan")), ("cadence_tolerance_s", float("inf")),
    ("cadence_tolerance_s", True),
])
def test_invalid_temporal_configuration(config, field, value):
    with pytest.raises(ValueError):
        replace(config, **{field: value})
