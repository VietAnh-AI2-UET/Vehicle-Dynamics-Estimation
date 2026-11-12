"""4B scenario criteria and offline sustained-convergence scoring."""

from dataclasses import asdict

import numpy as np
import pytest

from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m6_demo import rls_settings, run_demo
from benchmarks.m6_validation import DT, run_validation, sustained_event


@pytest.fixture(scope="module")
def validation():
    return run_validation()


def test_straight_60_seconds_exact_freeze_with_valid_corrections(validation):
    result = validation["scenarios"][0]
    summary = result["summary"]
    assert summary["total_frames"] == 6001 and summary["span_s"] >= 60.
    assert all(summary["criteria"].values())
    assert summary["gate_reasons"] == {"ay_threshold": 6001}
    for row in result["trace"]:
        assert row["vx"] > 8. and row["prerequisites"] == ()
        assert row["ay_corr"] == 0. and row["delta_road"] == row["vy"] == row["r_corr"] == 0.
        assert row["m6"]["theta"] == summary["initial"]["theta"]
        assert row["m6"]["covariance"] == summary["initial"]["covariance"]
        assert not row["gate_open"] and not row["m6"]["updated"] and row["frozen_on_skip"]
    assert all(abs(b["t"]-a["t"]-DT) < 1e-10 for a, b in zip(result["trace"], result["trace"][1:]))


def test_cf_step_tracks_with_same_state_and_no_backfill(validation):
    result = validation["scenarios"][1]
    summary, trace = result["summary"], result["trace"]
    assert summary["phases"]["post_step"]["before"] == summary["phases"]["pre_step"]["after"]
    assert trace[999]["m6"]["update_count"] == 997
    assert trace[1000]["m6"]["update_count"] == 998
    assert trace[999]["reference_scoring_only"][0] == 80000/1650
    assert trace[1000]["reference_scoring_only"][0] == 72000/1650
    assert all(r["reference_scoring_only"][1] == 95000/1650 for r in trace)
    assert summary["accepted_updates"] == summary["gate_open_frames"] == 2997
    assert summary["first_gate_open_t"] == .03
    assert summary["criteria"]["at_least_90pct_of_cf_change_tracked"]
    assert summary["criteria"]["cr_always_within_10pct_after_step"]
    assert summary["tracking"]["fraction_of_drop_tracked"] > .99
    assert summary["tracking"]["ratio_10pct_violations_after_confirmation"] == 0
    for row in trace:
        assert row["m6"]["updated"] == row["gate_open"]
        if row["m6"]["updated"]:
            assert row["observation_added"]
        assert row["prerequisites"] == ()


def test_convergence_reports_wall_and_gate_times_separately(validation):
    summary = validation["scenarios"][1]["summary"]
    event = summary["tracking"]["ratio_10pct_event"]
    assert event["confirmed_t"]-event["band_start_t"] >= 1.-1e-12
    assert event["elapsed_since_step_s"] == pytest.approx(1.11)
    assert event["post_step_gate_open_s"] == pytest.approx(1.12)
    assert event["cumulative_gate_open_s"] == pytest.approx(11.09)
    assert summary["criteria"]["convergence_within_10s_gate_open"]
    assert summary["tracking"]["ratio_1pct_event_diagnostic"]["elapsed_since_step_s"] > event["elapsed_since_step_s"]


def test_covariance_and_sigma_are_logged_without_calibration_claim(validation):
    result = validation["scenarios"][1]
    for row in result["trace"]:
        np.testing.assert_array_equal(row["sigma_proxy"], np.sqrt(np.diag(row["m6"]["covariance"])))
    before = result["summary"]["phases"]["post_step"]["before"]["sigma_proxy"]
    after = result["summary"]["final"]["sigma_proxy"]
    assert result["summary"]["criteria"]["sigma_proxy_point_both_fall_after_step"] == all(a < b for a, b in zip(after, before))


def scoring_rows(mode):
    rows = []
    for n in range(101):
        inside = True if mode in ("sustained", "gate_interruption") else n == 0 if mode == "crossing" else n < 100
        opened = not (mode == "gate_interruption" and n == 50)
        rows.append(dict(t=n*DT, gate_open=opened, m6=dict(updated=opened), inside=inside,
                         cumulative_gate_open_s=(n+1)*DT, post_step_gate_open_s=(n+1)*DT))
    return rows


@pytest.mark.parametrize("mode,qualifies", [("crossing", False), ("interrupted", False),
                                            ("gate_interruption", False), ("sustained", True)])
def test_single_crossing_or_interruption_is_not_convergence(mode, qualifies):
    event = sustained_event(scoring_rows(mode), lambda row: row["inside"], 0.)
    assert (event is not None) == qualifies
    if event:
        assert event["confirmed_t"] == 1. and event["post_step_gate_open_s"] == 1.01


def test_baseline_settings_and_original_4a_preserved(validation):
    temporal, richness = experimental_settings()
    assert validation["m5_config"] == dict(temporal=asdict(temporal), richness=asdict(richness))
    assert validation["rls_config"] == asdict(rls_settings())
    original = run_demo()
    assert original["final"]["update_count"] == 97
    assert original["final_error_l2"] == pytest.approx(.005392895606334897)


def test_validation_is_deterministic(validation):
    assert run_validation() == validation
