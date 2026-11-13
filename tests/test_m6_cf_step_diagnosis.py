"""5C causal capture, offline isolation, exact mask and source-time scoring."""

from dataclasses import asdict, replace
import json
from types import SimpleNamespace

import numpy as np
import pytest

from benchmarks.m6_cf_step_diagnosis import (
    VARIANTS, capture_causal, extended_sensor_stream, identity, offline_inputs,
    reference_index, reference_targets, replay_variant, score_trajectory,
    summarize_capture, suspect_measurements, verify_5b,
)
from benchmarks.m6_dual_comparison import compare_case, sensor_stream
from benchmarks.m5_replay_adapter import M5ReplayRunner
from vde.bias_feedback import BiasFeedbackIntegrator
from vde.excitation_richness import InformationRichnessGate
from vde.state_estimator import VehicleStateEKF


@pytest.fixture(scope="module")
def capture():
    return capture_causal()


@pytest.fixture(scope="module")
def variants(capture):
    return {name: replay_variant(capture, name) for name in VARIANTS}


def test_baseline_reproduces_original_5b_every_state_and_gate(capture, tmp_path):
    original = compare_case("cf_step_10pct")
    prior = tmp_path / "prior.json"
    prior.write_text(json.dumps(dict(scenarios=[original])))
    assert verify_5b(capture, prior)["exact_all_frame_rls_theta_covariance_count_reason_and_mask"]
    result = summarize_capture(capture)
    assert result["accepted_updates"] == result["gate_open_frames"] == 544
    assert result["post_step_accepted_updates"] == 288
    assert result["post_step_gate_open_s"] == 2.88
    assert result["scores"]["before_step"]["update_count"] == 256
    np.testing.assert_allclose(result["scores"]["final"]["theta"],
                               [38.20820947419232, 46.102903661875395], rtol=0, atol=1e-12)
    # A changed gate decision is a hard stop before substitution interpretation.
    original["trace"][800]["gate_open"] = False
    prior.write_text(json.dumps(dict(scenarios=[original])))
    with pytest.raises(ValueError, match="stop before variants"):
        verify_5b(capture, prior)


def test_capture_never_reads_reference_bundle(capture):
    class ForbiddenReference:
        def __getitem__(self, _):
            raise AssertionError("truth read during causal capture")

        def __iter__(self):
            raise AssertionError("truth iterated during causal capture")

    poisoned = capture_causal((phase, sample, ForbiddenReference())
                              for phase, sample, _ in sensor_stream("cf_step_10pct"))
    assert poisoned.initial == capture.initial
    assert poisoned.frames == capture.frames


def test_fixed_mask_replay_is_exact_and_all_variants_share_observation_identities(capture, variants):
    expected = [identity(f) for f in capture.frames if f.result.updated]
    assert variants["baseline_replay"]["trajectory"] == [asdict(f.result) for f in capture.frames]
    for result in variants.values():
        assert result["initial"] == capture.initial
        assert result["identical_acceptance_mask"]
        assert result["actual_observation_identities"] == result["intended_observation_identities"] == expected
        assert result["intended_mask_sha256"] == result["actual_mask_sha256"]
        assert not result["rejected_intended_candidates"]
        assert result["accepted_updates"] == 544
        assert result["post_step_accepted_updates"] == 288


@pytest.mark.parametrize("variant", VARIANTS[1:])
def test_substitutions_change_only_declared_values_after_gate(capture, variant):
    f = next(f for f in capture.frames if f.result.updated and f.mapped.frame.t > 9.)
    before = asdict(f)
    mapped, obs = offline_inputs(f, reference_index(capture), variant)
    assert mapped.decision is f.mapped.decision
    assert obs.source_times == f.observation.source_times
    assert obs.frame_id == f.observation.frame_id
    assert obs.ay_corr is f.observation.ay_corr
    assert mapped.frame.ay_corr is f.mapped.frame.ay_corr
    assert mapped.frame.v is f.mapped.frame.v
    assert mapped.frame.delta_road is f.mapped.frame.delta_road
    if variant not in ("reference_vy_only", "combined_reference_vy_r_endpoint"):
        assert mapped.vy is f.mapped.vy
    if variant not in ("reference_r_only", "combined_reference_vy_r_endpoint"):
        assert mapped.frame.r_corr is f.mapped.frame.r_corr
    if variant in ("reference_vy_only", "reference_r_only"):
        assert obs.yaw_accel is f.observation.yaw_accel
    assert asdict(f) == before


def test_offline_substitution_cannot_call_live_pipeline(capture, variants, monkeypatch):
    def forbidden(*args, **kwargs):
        raise AssertionError("offline diagnostic called live pipeline")

    monkeypatch.setattr(M5ReplayRunner, "step", forbidden)
    monkeypatch.setattr(VehicleStateEKF, "update", forbidden)
    monkeypatch.setattr(InformationRichnessGate, "update", forbidden)
    monkeypatch.setattr(BiasFeedbackIntegrator, "process", forbidden)
    assert replay_variant(capture, "reference_vy_only") == variants["reference_vy_only"]


def test_candidate_rejection_is_reported_without_forcing_mask(capture):
    references = {t: dict(ref, vy=100.) for t, ref in reference_index(capture).items()}
    result = replay_variant(capture, "reference_vy_only", references)
    assert not result["identical_acceptance_mask"]
    assert result["rejected_intended_candidates"]
    assert len(result["intended_observation_identities"]) == 544
    assert result["actual_observation_identities"] != result["intended_observation_identities"]
    assert result["intended_mask_sha256"] != result["actual_mask_sha256"]
    previous = result["initial"]
    for row in result["trajectory"]:
        if not row["updated"]:
            assert row["theta"] == previous["theta"] and row["covariance"] == previous["covariance"]
        previous = row


def test_interval_targets_use_original_support_and_endpoint_source_time():
    # Processing time deliberately differs from gyro support; r(t)=t^2.
    frame = SimpleNamespace(mapped=SimpleNamespace(frame=SimpleNamespace(t=99.)),
                            derivative=SimpleNamespace(support=(1., 1.02)))
    references = {t: dict(r=t*t, yaw_accel=2*t) for t in (1., 1.02)}
    mean, endpoint = reference_targets(frame, references)
    assert mean == pytest.approx(2.02)
    assert endpoint == pytest.approx(2.04)
    assert mean != endpoint


def test_native_residuals_offset_algebra_and_step_crossing(capture):
    measurements = suspect_measurements(capture)
    assert [r["support"] for r in measurements["derivative_intervals_crossing_step"]] == [[7.99, 8.]]
    assert measurements["derivative_intervals_crossing_step"][0]["accepted"]
    for period, n in (("pre_step", 256), ("post_step", 288)):
        summary = measurements["summary"][period]
        assert summary["vy_error_mps"]["n"] == n
        assert summary["derivative_algebra_error_radps2"]["max_abs"] < 3e-15
    for row in measurements["accepted_frame_measurements"]:
        assert row["planted_weighted_residual_l2"] == pytest.approx(np.hypot(
            row["planted_lateral_residual_mps2"]/.2, row["planted_yaw_residual_radps2"]/.2))
        assert row["corrected_derivative_minus_true_mean_radps2"] == pytest.approx(
            row["derivative_offset_contribution_radps2"], abs=1e-14)


def test_post_step_scoring_includes_closed_frames_and_signed_frozen_error(capture, variants):
    frozen = [dict(theta=capture.initial["theta"], updated=False) for _ in capture.frames]
    scores = score_trajectory(capture, frozen)
    assert scores["post_step_frames"] == 701
    assert scores["final_signed_relative_error_pct"] == pytest.approx([100/9, 0.])
    assert scores["post_step_signed_relative_error_mean_pct"] == pytest.approx([100/9, 0.])
    interval = variants["reference_yaw_interval_only"]["scores"]
    endpoint = variants["reference_yaw_endpoint_only"]["scores"]
    assert interval["final"]["theta"] != endpoint["final"]["theta"]
    assert endpoint["final_absolute_relative_error_pct"][1] < interval["final_absolute_relative_error_pct"][1]


def test_extended_run_preserves_prefix_and_recomputes_authorization(capture):
    extended = capture_causal(extended_sensor_stream())
    # The original straight return begins at 11 s; all preceding outputs identical.
    assert extended.frames[:1101] == capture.frames[:1101]
    result = summarize_capture(extended)
    assert result["post_step_gate_open_s"] >= 10.
    assert result["elapsed_since_step_s"] == 16.
    assert result["post_step_accepted_updates"] == 1524
    assert result["reached_10s_gate_open_at"] == 18.63
    assert result["tracking_10pct"] is None
    assert result["post_step_gate_reasons"] == dict(richness_open=1524, weak_information=77)
    assert result["scores"]["final_absolute_relative_error_pct"][1] > 10.
