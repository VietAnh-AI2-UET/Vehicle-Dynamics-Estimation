"""Causal derivative contract and actual integrated M2/M3/M5/M6 evidence."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m3_pipeline import PipelineRunner
from benchmarks.m6_integrated_simulation import (
    CorrectedYawDerivative, DerivativeResult, aligned_observation, calibrated_ay,
    run_integrated, simulated_stream,
)
from tests.test_excitation_gate_temporal import sample
from vde.bias_feedback import CorrectionMode as C
from vde.bias_removal import Signal
from vde.excitation_richness import LateralVelocity


def frame(n, offset=0.):
    f = sample(n)
    return replace(f, r_corr=replace(f.r_corr, signal=Signal(.1+2*f.t-offset, True, f.t),
                                   correction=replace(f.r_corr.correction, offset=offset)))


def test_backward_derivative_uses_original_interval_and_offset_slew():
    derivative = CorrectedYawDerivative()
    assert derivative.update(frame(0), C.M3).signal is None
    result = derivative.update(frame(1, .0001), C.M3)
    assert result.signal.value == pytest.approx(1.99)
    assert result.offset_slew_radps2 == pytest.approx(.01)
    assert result.support == (0., .01) and result.signal.source_t == .01


def test_held_samples_do_not_refresh_history():
    derivative = CorrectedYawDerivative()
    first = frame(0)
    derivative.update(first, C.M3)
    held = replace(frame(1), r_corr=first.r_corr)
    result = derivative.update(held, C.HOLD_M3)
    assert result.reason == "held_gyro" and result.signal is None
    result = derivative.update(frame(2), C.M3)
    assert result.support == (0., .02) and result.signal.value == pytest.approx(2.)


def test_held_raw_value_change_invalidates_history():
    derivative = CorrectedYawDerivative()
    derivative.update(frame(0), C.M3)
    changed = replace(frame(1), r_corr=replace(frame(1).r_corr, signal=Signal(.2, True, 0.)))
    assert derivative.update(changed, C.M3).reason == "held_raw_value_changed"
    assert derivative.update(frame(2), C.M3).reason == "derivative_warmup"


def test_handover_and_offset_jump_discard_crossing_pair():
    derivative = CorrectedYawDerivative()
    derivative.update(frame(0), C.INITIAL)
    assert derivative.update(frame(1), C.M3).reason == "correction_handover"
    assert derivative.update(frame(2), C.HOLD_M3).signal is not None
    assert derivative.update(frame(3, .002), C.M3).reason == "correction_offset_jump"
    assert derivative.update(frame(4, .002), C.M3).signal is not None


@pytest.mark.parametrize("fault", ["cycle", "epoch", "future", "invalid", "missing_correction", "sample_gap"])
def test_derivative_invalidates_incompatible_history(fault):
    derivative = CorrectedYawDerivative()
    derivative.update(frame(0), C.M3)
    f = frame(1)
    if fault == "cycle":
        f = replace(f, frame_id=replace(f.frame_id, cycle_id=2))
    elif fault == "epoch":
        f = replace(f, m3_epoch=1)
    elif fault == "future":
        f = replace(f, r_corr=replace(f.r_corr, signal=Signal(.2, True, .02)))
    elif fault == "invalid":
        f = replace(f, r_corr=replace(f.r_corr, signal=Signal(.2, False, .01)))
    elif fault == "missing_correction":
        f = replace(f, r_corr=replace(f.r_corr, correction=None))
    else:
        # Grid stays consecutive, but source support exceeds 25 ms.
        derivative.update(replace(frame(1), r_corr=frame(0).r_corr), C.M3)
        derivative.update(replace(frame(2), r_corr=frame(0).r_corr), C.M3)
        f = frame(3)
    assert derivative.update(f, C.M3).signal is None


def test_target_alignment_strict_and_calibration_hold_preserved():
    f = frame(1)
    vy = LateralVelocity(f.frame_id, f.m3_epoch, Signal(0., True, f.t))
    context = SimpleNamespace(frame=f, vy=vy)
    assert aligned_observation(context, DerivativeResult(Signal(2., True, 0.), "available"))[0] is None
    obs, reason = aligned_observation(context, DerivativeResult(Signal(2., True, .01), "available"))
    assert reason == "aligned" and obs.ay_corr == f.ay_corr.signal
    _, ego, _ = next(simulated_stream())
    held = replace(ego, raw=replace(ego.raw, t=.01))
    calibrated = calibrated_ay(held)
    assert calibrated.signal.source_t == calibrated.correction.information_t == 0.
    assert calibrated.signal.value == 0.


@pytest.fixture(scope="module")
def integrated():
    return run_integrated()


def test_actual_pipeline_updates_and_freezes_on_every_skip(integrated):
    assert integrated["final"]["update_count"] > 0
    assert integrated["first_gate_open_t"] == integrated["first_update_t"] == 5.19
    before = integrated["initial"]
    for row in integrated["trace"]:
        result = row["m6"]
        if not result["updated"]:
            assert result["theta"] == before["theta"] and result["covariance"] == before["covariance"]
            assert row["exact_freeze_on_skip"]
        else:
            assert row["gate_open"] and row["observation_added"]
            assert row["alignment_reason"] == "aligned"
            assert row["yaw_derivative"]["signal"]["source_t"] == row["ay_corr"]["signal"]["source_t"]
        before = result
    assert integrated["phases"]["straight_before"]["updates"] == 0
    tail = [r for r in integrated["trace"] if r["t"] > 11.11]
    assert all(not r["m6"]["updated"] for r in tail)
    assert all(p["exact_freeze_on_skips"] for p in integrated["phases"].values())


def test_m3_and_yaw_are_unmodified_actual_outputs(integrated):
    runner = PipelineRunner(synthetic_settings("straight"))
    for (_, ego, reference), row in zip(simulated_stream(), integrated["trace"]):
        output = runner.step(ego)
        assert row["r_corr"]["signal"]["value"] == output.correction.r.corrected_value
        assert row["m3_vy"] == (output.estimate.vy_mps if output.estimate else None)
        assert row["m3_information_t"] == (output.estimate.information_t if output.estimate else None)
        assert row["m3_lateral_valid"] == bool(output.estimate and output.estimate.lateral_valid)
        assert row["m3_health"] == (output.estimate.health.value if output.estimate else None)
        assert row["ay_corr"]["signal"]["value"] == pytest.approx(reference["ay"], abs=1e-15)
        if row["vy"]:
            assert row["vy"]["signal"]["source_t"] == output.estimate.information_t


def test_derivative_is_backward_measurement_difference_not_oracle(integrated):
    previous = None
    for row in integrated["trace"]:
        derivative = row["yaw_derivative"]
        if derivative["signal"]:
            t0, t1 = derivative["support"]
            assert t1 == row["r_corr"]["signal"]["source_t"] == row["t"]
            assert previous is not None and t0 == previous["t"]
            expected = (row["r_corr"]["signal"]["value"]-previous["r_corr"]["signal"]["value"])/(t1-t0)
            assert derivative["signal"]["value"] == expected
        previous = row
    errors = integrated["derivative_error_scoring_only"]
    assert errors["max"] > .01  # Backward interval target differs from instantaneous plant r_dot.
    assert errors["unavailable"] > 0


def test_integrated_trace_deterministic(integrated):
    assert integrated == run_integrated()
