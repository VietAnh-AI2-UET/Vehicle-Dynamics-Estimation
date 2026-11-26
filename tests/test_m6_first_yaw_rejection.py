"""5E observed baseline, isolated snapshots and coherent one-step interventions."""

from copy import deepcopy
from dataclasses import replace
from itertools import islice

import numpy as np
import pytest

from benchmarks.m6_dual_comparison import sensor_stream
from benchmarks.m6_parameter_feedback import ParameterFeedbackRunner, capture_pair
from benchmarks.m6_first_yaw_rejection import (
    canonical_hash, capture_clean, first_divergences, four_cases, one_step,
    verify_saved_5d,
)


@pytest.fixture(scope="module")
def capture():
    return capture_clean()


@pytest.fixture(scope="module")
def cases(capture):
    return four_cases(capture)


def test_observation_reproduces_both_original_clean_traces(capture):
    original = capture_pair(sensor_stream("clean_5a"))
    assert original["sensor_sha256"] == capture["sensor_sha256"]
    for name in ("control", "candidate"):
        rows = [{k: v for k, v in r.items() if k != "phase"} for r in original["traces"][name]]
        assert canonical_hash(rows) == canonical_hash(capture["traces"][name])
    a, b = (capture["traces"][n] for n in ("control", "candidate"))
    assert a[-1]["rls"]["update_count"] == 538
    assert b[-1]["rls"]["update_count"] == 26
    assert b[519]["rls"]["updated"] and b[519]["rls"]["update_count"] == 1
    assert b[520]["parameter_feedback"]["source_cycle"] == 519
    assert b[544]["rls"]["updated"] and b[544]["rls"]["update_count"] == 26
    assert not any(r["rls"]["updated"] for r in b[545:])
    assert b[545]["m3"]["nis"] == pytest.approx(30.771468611554667, abs=1e-10)
    assert b[545]["gate"]["reason"] == "m3_predict_only"
    assert b[549]["m2_yaw"]["expiry_reason"] == "hold_expired"
    assert b[549]["m2_yaw"]["mode"] == "passthrough"
    assert b[549]["m3"]["lateral_valid"]
    assert not b[550]["m3"]["lateral_valid"] and not b[550]["m3"]["yaw_bias_valid"]


@pytest.mark.parametrize("branch,label", [("control", "nominal"), ("candidate", "cycle544_ratios")])
def test_diagonals_reproduce_entire_recorded_m3_result(capture, cases, branch, label):
    result = cases[branch+"__"+label]
    recorded = capture["traces"][branch][545]["m3"]
    assert canonical_hash(result["runtime_result"]) == canonical_hash(recorded)
    assert result["yaw_decision"] == ("accept" if branch == "control" else "reject")


@pytest.mark.parametrize("branch", ["control", "candidate"])
def test_within_snapshot_only_model_ratios_change(capture, cases, branch):
    snapshot = capture["snapshots"][branch][545]
    before = canonical_hash(snapshot.payload())
    a, b = (cases[branch+"__"+label] for label in ("nominal", "cycle544_ratios"))
    for field in ("raw_gyro_radps", "corrected_gyro_radps", "applied_offset_radps", "dt", "nis_limit"):
        assert a[field] == b[field]
    for key in a["model"]:
        if key not in ("cf_n_per_rad", "cr_n_per_rad"):
            assert a["model"][key] == b["model"][key]
    assert a["predicted_total_yaw_bias_radps"] == b["predicted_total_yaw_bias_radps"]
    assert a["predicted_yaw_radps"] != b["predicted_yaw_radps"]
    assert a["predicted_covariance"] != b["predicted_covariance"]
    # Re-evaluation is deterministic and cannot change saved/live evidence.
    nominal = ParameterFeedbackRunner().settings.nominal
    numerical = {k: v for k, v in a.items() if k not in ("snapshot_branch", "model_label", "diagonal")}
    assert canonical_hash(one_step(snapshot, nominal)) == canonical_hash(numerical)
    assert canonical_hash(snapshot.payload()) == before


def test_snapshots_are_detached_from_later_filter_evolution(capture):
    clone = deepcopy(capture["snapshots"]["candidate"][545])
    original = capture["snapshots"]["candidate"][545]
    before = canonical_hash(original.payload())
    clone.before._x[:] = 123.
    clone.before._p[:] = 456.
    clone.before._controls.clear()
    assert canonical_hash(original.payload()) == before
    # Capture is before prediction at 545, exactly the completed 544 posterior.
    previous = capture["traces"]["candidate"][544]["m3"]
    np.testing.assert_array_equal(original.before._x, previous["state"])
    np.testing.assert_array_equal(original.before._p, previous["covariance"])


@pytest.mark.parametrize("key", ["control__nominal", "control__cycle544_ratios",
                                  "candidate__nominal", "candidate__cycle544_ratios"])
def test_total_bias_offset_convention_and_full_runtime_decision(cases, key):
    case = cases[key]
    assert case["raw_gyro_radps"] - case["applied_offset_radps"] == case["corrected_gyro_radps"]
    assert case["innovation"] == pytest.approx(case["raw_equivalent_innovation"], abs=2e-17)
    assert case["predicted_raw_gyro_radps"] == case["predicted_yaw_radps"] + case["predicted_total_yaw_bias_radps"]
    assert case["nis"] == case["innovation"]**2/case["innovation_variance"]
    assert case["nis_limit"] == 25.
    assert case["runtime_result"]["yaw_update_used"] == (case["nis"] <= 25.)
    assert case["runtime_result"]["nis"] == case["nis"]


def test_first_divergence_separates_prediction_from_posterior_bias(capture):
    first = first_divergences(capture)
    for key in ("model", "predicted_yaw", "innovation", "nis", "posterior_bias"):
        assert first[key]["cycle"] == 520
    assert first["predicted_bias"]["cycle"] == 521
    assert first["pre_state"]["cycle"] == 521
    assert first["pre_covariance"]["cycle"] == 521


def test_counterfactual_does_not_allow_mass_intervention(capture):
    snapshot = capture["snapshots"]["candidate"][545]
    with pytest.raises(ValueError, match="only model stiffnesses"):
        one_step(snapshot, replace(snapshot.before.nominal, mass_kg=2000.))


def test_capture_never_reads_reference_sidecar(capture):
    class Forbidden:
        def __getitem__(self, _):
            raise AssertionError("reference read in causal capture")

        def __iter__(self):
            raise AssertionError("reference iterated in causal capture")

    poisoned = capture_clean((phase, sample, Forbidden()) for phase, sample, _ in
                            islice(sensor_stream("clean_5a"), 551))
    for name in ("control", "candidate"):
        assert canonical_hash(poisoned["traces"][name]) == canonical_hash(capture["traces"][name][:551])


def test_saved_baseline_discrepancy_stops_before_counterfactuals(monkeypatch, tmp_path):
    import benchmarks.m6_first_yaw_rejection as diagnostic
    prior = tmp_path/"prior.json"
    prior.write_text('{"baseline": 1}')
    monkeypatch.setattr(diagnostic, "run_experiment", lambda: dict(baseline=2))
    with pytest.raises(ValueError, match="stop before counterfactuals"):
        verify_saved_5d(prior)
