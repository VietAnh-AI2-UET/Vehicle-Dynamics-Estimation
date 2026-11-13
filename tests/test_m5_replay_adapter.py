"""Real M2/M3 paths and explicitly typed synthetic upstream controls."""

from dataclasses import replace

import pytest

from benchmarks.m3_end_to_end import synthetic_settings, synthetic_stream
from benchmarks.m3_pipeline import EgoSample, PipelineRunner
from benchmarks.m5_replay_adapter import DeclaredLateralCorrection, M5ReplayAdapter, M5ReplayRunner
from benchmarks.m5_synthetic import declaration, synthetic_pair
from vde.bias_removal import Signal
from vde.excitation_gate import Correction, ExcitationConfig, ExcitationReason as T, TemporalExcitationConfig
from vde.excitation_richness import RichnessConfig, RichnessReason as R
from vde.state_estimator import EKFHealth


@pytest.fixture
def configs():
    return (TemporalExcitationConfig(ExcitationConfig(.03, .03, .03, .03, .2, .02, 1e-9), 3, 7., .5, 1e-6),
            RichnessConfig(.1, 12, 4, 2., .03, .02, 1., 1., 50., 50., .1, .1, .1))


@pytest.fixture
def actual():
    settings = synthetic_settings("sine_steer")
    runner = PipelineRunner(settings)
    pairs = []
    for item in synthetic_stream("sine_steer", samples=240):
        pairs.append((item.ego, runner.step(item.ego)))
    return settings, pairs


def test_actual_default_raw_ay_never_authorizes_and_pipeline_unchanged(configs):
    settings = synthetic_settings("sine_steer")
    baseline = PipelineRunner(settings)
    combined = M5ReplayRunner(settings, *configs)
    startup = False
    for item in synthetic_stream("sine_steer", samples=300):
        expected = baseline.step(item.ego)
        result = combined.step(item.ego)
        assert result.pipeline.correction == expected.correction
        assert result.pipeline.estimate == expected.estimate
        assert result.pipeline.decision == expected.decision
        assert not result.m5.decision.gate_open
        assert "fr_c4_ay_correction_unavailable" in result.m5.prerequisites
        assert result.m5.frame.ay_corr.signal == item.ego.raw.ay
        startup |= result.pipeline.estimate is None
    assert startup


def test_actual_steering_and_applied_yaw_not_current_feedback(configs, actual):
    settings, pairs = actual
    adapter = M5ReplayAdapter(settings.nominal, *configs)
    differing = False
    for sample, outcome in pairs:
        result = adapter.update(sample, outcome)
        assert result.frame.v.signal == sample.raw.ego.v
        assert result.frame.delta_road.signal.value == sample.steering_wheel_angle.value/settings.nominal.steering_ratio
        assert result.frame.delta_road.signal.source_t == sample.steering_wheel_angle.source_t
        assert result.frame.r_corr.signal.value == outcome.correction.r.corrected_value
        assert result.frame.r_corr.signal.source_t == sample.raw.ego.r.source_t
        correction = result.frame.r_corr.correction
        if correction:
            assert correction.information_t == outcome.correction.r.selected.information_t
            assert correction.offset == outcome.correction.r.applied_offset
            assert result.frame.r_corr.signal.value == sample.raw.ego.r.value-correction.offset
            if outcome.estimate and outcome.estimate.total_yaw_bias_radps is not None:
                differing |= correction.offset != outcome.estimate.total_yaw_bias_radps
        if result.vy:
            assert result.vy.signal.source_t == outcome.estimate.information_t
        assert result.frame.m3_epoch == sample.m3_epoch
    assert differing
    assert adapter.geometry.rho_m2 == settings.nominal.inertia_kgm2/settings.nominal.mass_kg


def test_actual_corrected_transient_opt_in_then_missing_closes(configs):
    temporal, richness = configs
    # Explicit research sensitivity for the slow sine fixture, not a production default.
    richness = replace(richness, min_variation=.001)
    runner = M5ReplayRunner(synthetic_settings("sine_steer"), temporal, richness,
                            allow_test_ay_correction=True)
    seen = set()
    did_open = False
    for item in synthetic_stream("sine_steer", samples=350):
        result = runner.step(item.ego, corrected_ay=declaration(item.ego) if not did_open else None)
        seen.add(result.m5.decision.reason)
        if did_open:
            assert not result.m5.decision.gate_open and result.m5.decision.observations == 0
            assert "fr_c4_ay_correction_unavailable" in result.m5.prerequisites
            break
        did_open = result.m5.decision.gate_open
    assert did_open and T.DWELL_PENDING in seen and R.WARMUP in seen


@pytest.fixture
def synthetic(actual):
    settings, pairs = actual
    template = next(pair for pair in reversed(pairs) if pair[1].estimate.health is EKFHealth.TRACKING
                    and pair[1].correction.r.selected is not None)
    return settings, template


def test_corrected_transient_warmup_open_then_missing_correction(configs, synthetic):
    settings, template = synthetic
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    outputs = []
    for n in range(8):
        sample, outcome = synthetic_pair(n, settings, template)
        outputs.append(adapter.update(sample, outcome, corrected_ay=declaration(sample)))
    assert [r.decision.reason for r in outputs[:3]] == [T.DWELL_PENDING, T.DWELL_PENDING, R.WARMUP]
    assert outputs[-1].decision.gate_open
    sample, outcome = synthetic_pair(8, settings, template)
    missing = adapter.update(sample, outcome)
    assert not missing.decision.gate_open and missing.decision.observations == 0
    assert missing.decision.reason is T.INPUT_STATUS
    assert "fr_c4_ay_correction_unavailable" in missing.prerequisites


@pytest.mark.parametrize("fault", ["ay_invalid", "future_ay", "expired", "wrong_provenance", "m3_missing",
                                  "m3_invalid", "predict", "vy_missing_time", "wrong_outcome", "wrong_m3_epoch"])
def test_invalid_mapping_closes(configs, synthetic, fault):
    settings, template = synthetic
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    for n in range(8):
        sample, outcome = synthetic_pair(n, settings, template)
        previous = adapter.update(sample, outcome, corrected_ay=declaration(sample))
    assert previous.decision.gate_open
    sample, outcome = synthetic_pair(8, settings, template)
    ay = declaration(sample)
    if fault == "ay_invalid":
        ay = replace(ay, signal=replace(ay.signal, valid=False))
    elif fault == "future_ay":
        ay = replace(ay, signal=replace(ay.signal, source_t=sample.raw.t+.01))
    elif fault == "expired":
        ay = replace(ay, correction=replace(ay.correction, information_t=sample.raw.t-1.))
    elif fault == "wrong_provenance":
        ay = replace(ay, provenance="truth:ay")
    elif fault == "m3_missing":
        outcome = replace(outcome, estimate=None)
    elif fault == "m3_invalid":
        outcome = replace(outcome, estimate=replace(outcome.estimate, lateral_valid=False))
    elif fault == "predict":
        outcome = replace(outcome, estimate=replace(outcome.estimate, health=EKFHealth.PREDICT_ONLY))
    elif fault == "vy_missing_time":
        outcome = replace(outcome, estimate=replace(outcome.estimate, information_t=None))
    elif fault == "wrong_outcome":
        outcome = replace(outcome, correction=replace(outcome.correction, t=.07))
    elif fault == "wrong_m3_epoch":
        outcome = replace(outcome, estimate=replace(outcome.estimate,
                          feedback=replace(outcome.estimate.feedback, m3_epoch=1)))
    result = adapter.update(sample, outcome, corrected_ay=ay)
    assert not result.decision.gate_open and result.decision.observations == 0
    if fault == "vy_missing_time":
        assert result.vy is None and "vy_evidence_unavailable" in result.prerequisites


def test_injection_is_opt_in(configs, synthetic):
    settings, template = synthetic
    sample, outcome = synthetic_pair(0, settings, template)
    result = M5ReplayAdapter(settings.nominal, *configs).update(sample, outcome, corrected_ay=declaration(sample))
    assert not result.decision.gate_open
    assert "ay_declaration_rejected" in result.prerequisites


@pytest.mark.parametrize("fault", ["missing_time", "not_applied", "not_approved", "expired_selection"])
def test_yaw_evidence_not_fabricated(configs, synthetic, fault):
    settings, template = synthetic
    sample, outcome = synthetic_pair(0, settings, template)
    axis = outcome.correction.r
    if fault == "missing_time":
        axis = replace(axis, selected=replace(axis.selected, information_t=None))
    elif fault == "not_applied":
        axis = replace(axis, correction_applied=False)
    elif fault == "not_approved":
        axis = replace(axis, estimate_approved=False)
    else:
        axis = replace(axis, selected=None, estimate_approved=False, correction_applied=False)
    outcome = replace(outcome, correction=replace(outcome.correction, r=axis))
    result = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True).update(
        sample, outcome, corrected_ay=declaration(sample))
    assert result.frame.r_corr.correction is None
    assert "yaw_correction_unavailable" in result.prerequisites
    assert not result.decision.gate_open


@pytest.mark.parametrize("change", [dict(session="new"), dict(sensor_epoch=1), dict(m3_epoch=1)])
def test_epochs_clear_adapter_window(configs, synthetic, change):
    settings, template = synthetic
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    for n in range(8):
        sample, outcome = synthetic_pair(n, settings, template)
        adapter.update(sample, outcome, corrected_ay=declaration(sample))
    sample, outcome = synthetic_pair(8, settings, template, **change)
    result = adapter.update(sample, outcome, corrected_ay=declaration(sample))
    assert result.decision.reason is T.IDENTITY_CHANGED and result.decision.observations == 0


def test_held_observations_and_changed_vy_fixed_evidence(configs, synthetic):
    settings, template = synthetic
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    sample0, out0 = synthetic_pair(0, settings, template)
    result = adapter.update(sample0, out0, corrected_ay=declaration(sample0))
    assert result.decision.observations == 1
    sample1, out1 = synthetic_pair(1, settings, template)
    # Hold all five actual observation identities while the grid advances.
    sample1 = replace(sample1, raw=replace(sample1.raw, ego=replace(sample1.raw.ego, v=sample0.raw.ego.v,
                      r=sample0.raw.ego.r)), steering_wheel_angle=sample0.steering_wheel_angle)
    out1 = replace(out1, correction=replace(out1.correction, r=out0.correction.r),
                   estimate=replace(out1.estimate, vy_mps=out0.estimate.vy_mps, information_t=0.))
    result = adapter.update(sample1, out1, corrected_ay=declaration(sample1, Signal(2., True, 0.)))
    assert result.decision.observations == 1 and not result.decision.observation_added
    assert result.vy.signal.source_t == 0. and result.frame.delta_road.signal.source_t == 0.
    # An EKF prediction changing vy at the same information time must not be relabelled fresh.
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    adapter.update(sample0, out0, corrected_ay=declaration(sample0))
    out1 = replace(out1, estimate=replace(out1.estimate, vy_mps=out1.estimate.vy_mps+.01))
    result = adapter.update(sample1, out1, corrected_ay=declaration(sample1, Signal(2., True, 0.)))
    assert result.decision.reason is R.SOURCE_DISCONTINUITY


def test_actual_mixed_rate_information_time_and_prediction(configs):
    settings = synthetic_settings("source50")
    runner = PipelineRunner(settings)
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    previous = None
    observed_hold = changed_prediction = False
    for item in synthetic_stream("source50", samples=350):
        outcome = runner.step(item.ego)
        result = adapter.update(item.ego, outcome, corrected_ay=declaration(item.ego))
        if previous and result.vy and previous.vy and result.vy.signal.source_t == previous.vy.signal.source_t:
            observed_hold = True
            assert not result.decision.observation_added
            changed_prediction |= result.vy.signal.value != previous.vy.signal.value
            assert outcome.estimate.health is EKFHealth.PREDICT_ONLY
            assert not result.decision.gate_open
        previous = result
    assert observed_hold and changed_prediction


def test_skipped_cycle_and_missing_steering(configs, synthetic):
    settings, template = synthetic
    adapter = M5ReplayAdapter(settings.nominal, *configs, allow_test_ay_correction=True)
    for n in (0, 1, 3):
        sample, outcome = synthetic_pair(n, settings, template)
        result = adapter.update(sample, outcome, corrected_ay=declaration(sample))
    assert result.decision.reason is T.CYCLE_DISCONTINUITY and result.decision.observations == 0
    sample, outcome = synthetic_pair(4, settings, template)
    sample = replace(sample, steering_wheel_angle=Signal(None, False, .04))
    result = adapter.update(sample, outcome, corrected_ay=declaration(sample))
    assert result.frame.delta_road.signal.value is None
    assert result.decision.reason is T.MISSING_INPUT
