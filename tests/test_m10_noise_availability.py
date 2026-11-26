"""Declared-noise validation controls; no production calibration or GT gating."""

from dataclasses import replace
import json
from math import pi
from pathlib import Path
from types import SimpleNamespace

import pytest

from benchmarks import m10_noise_availability as validation
from benchmarks.m10_v0_replay import DEFAULT_HANDOFF, replay, settings_for_run
from benchmarks.m3_pipeline import ReferenceSample


@pytest.fixture(scope="module")
def run_dir():
    path = DEFAULT_HANDOFF/"out"/"straight_s42"
    if not path.is_dir():
        pytest.skip("external M10 v0 handoff absent; no invented sensor contract")
    return path


@pytest.fixture(scope="module")
def profile(run_dir):
    return validation.declared_noise_profile(run_dir)


def test_declared_profile_units_and_quantization(profile):
    assert profile["gaussian_variance_radps2"] == pytest.approx((.1*pi/180)**2)
    assert profile["quantization_variance_radps2"] == pytest.approx((.01*pi/180)**2/12)
    assert profile["yaw_variance"] == pytest.approx(3.0487126763653087e-6)
    assert "approximation" in profile["assumption"]


def test_only_r_changes_and_baseline_remains_identical(run_dir, profile):
    before = settings_for_run(run_dir)
    baseline = validation.apply_profile(before, profile, declared=False)
    declared = validation.apply_profile(before, profile, declared=True)
    assert baseline is before and baseline.ekf.yaw_variance == 1e-8
    restored = replace(declared, ekf=replace(declared.ekf, yaw_variance=before.ekf.yaw_variance))
    assert restored == before
    assert declared.nominal == before.nominal


def test_noise_profile_uses_signal_metadata_not_config_truth(tmp_path, run_dir, profile):
    meta = json.loads((run_dir/"meta.json").read_text())
    meta["config"] = dict(vehicle=dict(m=-1), faults=dict(b_r_deg_s=999), noise=dict(yaw_rate_deg_s=9))
    (tmp_path/"meta.json").write_text(json.dumps(meta))
    assert validation.declared_noise_profile(tmp_path) == profile


@pytest.mark.parametrize("value", [None, -1., float("nan")])
def test_invalid_declared_noise_is_not_guessed(tmp_path, run_dir, value):
    meta = json.loads((run_dir/"meta.json").read_text())
    meta["signals"]["Yaw rate, raw"]["noise_sigma"] = value
    (tmp_path/"meta.json").write_text(json.dumps(meta))
    with pytest.raises(ValueError):
        validation.declared_noise_profile(tmp_path)


def test_truth_support_classification_does_not_set_runtime_validity(run_dir, profile):
    settings = validation.apply_profile(settings_for_run(run_dir), profile, declared=True)
    # Identical frozen estimate under two scoring-only domain annotations.
    ref = ReferenceSample(0., 0., 0., 0.)
    estimate = SimpleNamespace(lateral_valid=True, yaw_bias_valid=True, vy_mps=.1, sideslip_rad=.01,
                               total_yaw_bias_radps=.02, nis=1., yaw_update_used=True,
                               innovation=.1, innovation_variance=.01, reason="accepted_yaw_update")
    row = dict(t=0., vx_ref=15., vy_ref=0., r_ref=0., delta_ref=0., ay_ref=0.)
    supported = validation.assess([(ref, estimate)], [row], settings)
    outside = validation.assess([(ref, estimate)], [dict(row, ay_ref=5.)], settings)
    assert estimate.yaw_bias_valid is True
    assert supported["counts"]["false_valid_bias_supported"] == 1
    assert outside["counts"]["valid_lateral_outside_reference_support"] == 1
    assert supported["supported_valid_only_accuracy"]["vy_mps"]["n"] == 1
    assert outside["supported_valid_only_accuracy"]["vy_mps"]["n"] == 0
    assert outside["supported_valid_only_accuracy"]["vy_mps"]["rmse"] is None


def test_invalid_samples_not_scored_as_zero(run_dir):
    settings = settings_for_run(run_dir)
    ref = ReferenceSample(0., 99., 1., 1.)
    row = dict(t=0., vx_ref=15., vy_ref=0., r_ref=0., delta_ref=0., ay_ref=0.)
    score = validation.assess([(ref, None)], [row], settings)
    assert score["counts"]["invalid_lateral_supported"] == 1
    assert score["supported_valid_only_accuracy"]["bias_degps"]["rmse"] is None


def test_baseline_replay_matches_saved_milestone4(run_dir):
    path = Path(".internal-reports/2026-11-11-m3-milestone-4-m10-v0-final.json")
    if not path.is_file():
        pytest.skip("historical local benchmark is unavailable")
    saved = json.loads(path.read_text())["runs"][0]
    actual = replay(run_dir)
    assert actual["overall"]["accuracy"] == saved["overall"]["accuracy"]
    assert actual["m3_reasons"] == saved["m3_reasons"]
    assert actual["overall"]["correction_modes"] == saved["overall"]["correction_modes"]
    for name, value in saved["overall"]["counts"].items():
        if name != "observed_10ms_overruns":
            assert actual["overall"]["counts"][name] == value


def test_profiled_replay_improves_supported_availability_without_using_truth(run_dir, profile):
    settings = validation.apply_profile(settings_for_run(run_dir), profile, declared=True)
    summary, trace = replay(run_dir, settings_override=settings, return_scoring_trace=True)
    import csv
    with (run_dir/"truth.csv").open(newline="") as stream:
        score = validation.assess(trace, list(csv.DictReader(stream)), settings)
    assert score["supported_moving_validity"] > .98
    assert score["counts"]["false_valid_bias_supported"] == 0
    assert score["counts"]["yaw_rejected_supported"] == 0
    assert summary["initialization"]["t"] == .72
    assert summary["overall"]["counts"]["feedback_causality_violations"] == 0


def test_nominal_override_cannot_replace_declared_vehicle(run_dir):
    settings = settings_for_run(run_dir)
    settings = replace(settings, nominal=replace(settings.nominal, mass_kg=1.))
    with pytest.raises(ValueError, match="nominal_params"):
        replay(run_dir, settings_override=settings)


def test_recovery_diagnostics_keep_limits_and_require_explicit_reset(profile):
    result = validation.recovery_controls(profile)
    runs = {(r["scenario"], r["profile"]): r for r in result["runs"]}
    returned = runs["high_ay_return", "declared"]
    interval = next(i for i in returned["assessment"]["support_intervals"] if i["start_kind"] == "return")
    assert interval["first_valid_t"] > interval["start_t"]
    assert interval["first_valid_t"] < interval["start_t"]+1.
    assert returned["settings"]["ekf"]["max_lateral_accel_mps2"] == 4.
    for label in ("baseline", "declared"):
        stuck = runs["spikes_no_reset", label]
        reset = runs["spikes_coordinator_reset", label]
        assert stuck["assessment"]["supported_moving_validity"] == 0.
        assert reset["assessment"]["supported_moving_validity"] > .5
        assert reset["reset_cycle"] == 100
        assert reset["assessment"]["counts"]["false_valid_bias_all"] == 0


def test_negative_controls_report_false_valids_instead_of_masking_them(profile):
    result = validation.negative_controls(profile, trials=2, samples=400, base_seed=20261110)
    cf = next(c for c in result["cases"] if c["specification"]["name"] == "cf_0.8")
    declared = cf["profiles"]["declared"]
    assert declared["availability"] > .9
    assert declared["counts"]["false_valid"] > 0
    for case in result["cases"]:
        for p in case["profiles"].values():
            assert p["counts"]["valid"]+p["counts"]["invalid"] == p["counts"]["opportunities"]
