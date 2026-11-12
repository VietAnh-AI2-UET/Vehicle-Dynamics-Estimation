"""AC-07 synthetic reference math, continuity and matched-ratio control."""

from dataclasses import asdict

import numpy as np
import pytest

from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m6_demo import rls_settings
from benchmarks.m6_load_validation import planted_load, run_load_validation, to_deg_per_g, understeer_gradient
from benchmarks.m6_validation import run_validation
from vde.excitation_richness import NominalGeometry, physical_design


@pytest.fixture(scope="module")
def validation():
    return run_load_validation()


@pytest.mark.parametrize("matched", [False, True])
def test_reference_ratios_and_fixed_geometry_inertia(matched):
    pre, post = planted_load(False, matched), planted_load(True, matched)
    assert pre["mass_kg"] == 1650. and post["mass_kg"] == 1950.
    assert pre["rho_m2"] == post["rho_m2"] == 2700/1650
    assert pre["lf_m"] == post["lf_m"] == 1.2 and pre["lr_m"] == post["lr_m"] == 1.5
    assert post["iz_kgm2"]/post["mass_kg"] == pytest.approx(pre["rho_m2"])
    for i, name in enumerate(("cf_n_per_rad", "cr_n_per_rad")):
        assert post["ratios"][i] == pytest.approx(post[name]/post["mass_kg"])
    if matched:
        assert pre["ratios"] == post["ratios"]
        assert post["cf_n_per_rad"]/pre["cf_n_per_rad"] == pytest.approx(1950/1650)
        assert post["cr_n_per_rad"]/pre["cr_n_per_rad"] == pytest.approx(1950/1650)
    else:
        assert post["cf_n_per_rad"] == 80000. and post["cr_n_per_rad"] == 95000.
        assert post["ratios"] == (80000/1950, 95000/1950)


def test_kus_units_values_and_display_conversion():
    pre, post = planted_load(False), planted_load(True)
    k = understeer_gradient(*pre["ratios"], 1.2, 1.5)
    assert k == pytest.approx(.003739035087719298)
    assert to_deg_per_g(k) == pytest.approx(2.1008877494652554)
    assert understeer_gradient(*post["ratios"], 1.2, 1.5)/k == pytest.approx(1950/1650)
    assert understeer_gradient(50., 40., 1.2, 1.5) == pytest.approx(0.)
    assert understeer_gradient(100., 40., 1.2, 1.5) < 0.


@pytest.mark.parametrize("ratio", [0., -1., float("nan")])
def test_invalid_ratio_not_used_for_kus(ratio):
    with pytest.raises(ValueError):
        understeer_gradient(ratio, 50., 1.2, 1.5)


@pytest.mark.parametrize("index", [0, 1])
def test_state_continuity_and_authorization(validation, index):
    scenario = validation["scenarios"][index]
    summary, trace = scenario["summary"], scenario["trace"]
    assert summary["phases"]["post_event"]["before"] == summary["phases"]["pre_event"]["after"]
    assert trace[999]["m6"]["update_count"] == 997
    assert trace[1000]["m6"]["update_count"] == 998
    assert summary["accepted_updates"] == summary["gate_open_frames"] == 2997
    assert summary["first_gate_open_t"] == .03
    assert summary["exact_freeze_on_every_skip"] and summary["prerequisites_always_available"]
    assert summary["gate_reasons"] == dict(dwell_pending=2, window_warmup=1, richness_open=2997)
    for row in trace:
        assert row["prerequisites"] == ()
        assert row["m6"]["updated"] == row["gate_open"]
        assert not row["gate_open"] or row["observation_added"]
        np.testing.assert_array_equal(row["sigma_proxy"], np.sqrt(np.diag(row["m6"]["covariance"])))


def test_fixed_stiffness_tracking_and_individual_persistence(validation):
    summary = validation["scenarios"][0]["summary"]
    assert all(summary["criteria"].values())
    assert all(x > .99 for x in summary["fractions_of_ratio_drop_tracked"])
    for event in summary["ratio_10pct_events"].values():
        assert event["confirmed_t"]-event["band_start_t"] >= 1.-1e-12
        assert event["post_event_gate_open_s"] <= 10.
        assert event["cumulative_gate_open_s"] > event["post_event_gate_open_s"]
    event = summary["joint_10pct_event"]
    assert event["elapsed_since_event_s"] == pytest.approx(1.60)
    assert event["post_event_gate_open_s"] == pytest.approx(1.61)
    assert summary["post_confirmation_violations"] == 0
    assert summary["kus_acceptance"]["online_tolerance"] is None
    assert summary["kus_acceptance"]["status"] == "unresolved"


def test_matched_ratio_control_has_no_observable_parameter_change(validation):
    control = validation["scenarios"][1]
    summary = control["summary"]
    assert summary["reference_ratio_drops"] == [0., 0.]
    assert summary["actual_ratio_drops"] == [0., 0.]
    assert summary["fractions_of_ratio_drop_tracked"] == [None, None]
    assert summary["matched_max_estimate_deviation_from_initial"] == [0., 0.]
    for row in control["trace"]:
        assert row["kus"]["estimate_rad_per_mps2"] == summary["initial"]["kus_rad_per_mps2"]
        assert row["kus"]["reference_rad_per_mps2"] == summary["initial"]["kus_rad_per_mps2"]
    # Covariance still evolves on accepted fresh data; constant ratios are not a freeze assertion.
    assert summary["initial"]["covariance"] != summary["final"]["covariance"]


def test_targets_are_regressor_consistent_and_covariance_not_truth_calibrated(validation):
    loaded, matched = validation["scenarios"]
    g = NominalGeometry(1.2, 1.5, 2700/1650)
    for a, b in zip(loaded["trace"], matched["trace"]):
        assert a["m6"]["covariance"] == b["m6"]["covariance"]
        phi = physical_design(a["vx"], a["vy"], a["delta_road"], a["r_corr"], g)
        np.testing.assert_allclose([a["ay_corr"], a["yaw_accel"]], phi @ a["planted_scoring_only"]["ratios"])


def test_configs_and_4b_sigma_finding_unchanged(validation):
    temporal, richness = experimental_settings()
    assert validation["m5_config"] == dict(temporal=asdict(temporal), richness=asdict(richness))
    assert validation["rls_config"] == asdict(rls_settings())
    previous = run_validation()
    assert previous["scenarios"][0]["summary"]["criteria"]["theta_exactly_unchanged"]
    assert not previous["scenarios"][1]["summary"]["criteria"]["sigma_proxy_point_both_fall_after_step"]


def test_load_trace_deterministic(validation):
    assert run_load_validation() == validation
