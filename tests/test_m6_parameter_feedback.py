"""5D delayed feedback contract; independent causal gate and default control."""

from copy import deepcopy
from dataclasses import asdict, replace
from itertools import islice

import numpy as np
import pytest

from benchmarks.m6_integrated_simulation import run_integrated
from benchmarks.m6_dual_comparison import sensor_stream
from benchmarks.m6_parameter_feedback import ParameterFeedbackRunner, capture_pair, score_pair
from vde.parameter_rls import RLSReason
import vde.state_estimator as m3_module


@pytest.fixture(scope="module")
def clean_capture():
    return capture_pair(sensor_stream("clean_5a"))


@pytest.fixture(scope="module")
def clean_scores(clean_capture):
    return score_pair(deepcopy(clean_capture), "clean_5a")


def test_default_fixed_nominal_reproduces_5a_entire_trace(clean_capture):
    assert not ParameterFeedbackRunner().enabled
    original = run_integrated()
    for a, b in zip(original["trace"], clean_capture["traces"]["control"]):
        assert a["m6"] == b["rls"]
        assert a["gate_open"] == b["gate"]["gate_open"]
        assert a["gate_reason"] == b["gate"]["reason"]
        assert a["r_corr"]["signal"]["value"] == b["m2_yaw"]["corrected_value"]
        assert a["m3_vy"] == (b["m3"]["vy_mps"] if b["m3"] else None)
        assert b["parameter_feedback"]["source"] is None
        assert not b["parameter_feedback"]["new_feedback_applied"]
        if b["parameter_feedback"]["ratios_used_by_m3"]:
            assert b["parameter_feedback"]["ratios_used_by_m3"] == original["initial"]["theta"]
    assert clean_capture["traces"]["control"][-1]["rls"]["update_count"] == 538


def test_one_cycle_delay_and_latest_accepted_source_on_every_tick(clean_capture):
    rows = clean_capture["traces"]["candidate"]
    control = clean_capture["traces"]["control"]
    nominal = ParameterFeedbackRunner().settings.nominal
    held = (nominal.cf_n_per_rad/nominal.mass_kg, nominal.cr_n_per_rad/nominal.mass_kg)
    source = None
    prior_accepted = False
    for row in rows:
        feedback = row["parameter_feedback"]
        assert feedback["source_cycle"] == source
        assert feedback["new_feedback_applied"] == prior_accepted
        assert feedback["accepted_ratio_snapshot"] == held
        if feedback["ratios_used_by_m3"]:
            assert feedback["ratios_used_by_m3"] == pytest.approx(held, abs=1e-13)
        if source is not None:
            assert source < row["frame_id"]["cycle_id"]
        if row["rls"]["updated"]:
            held, source = row["rls"]["theta"], row["frame_id"]["cycle_id"]
            assert feedback["staged_for_next_prediction"]["theta"] == held
        prior_accepted = row["rls"]["updated"]
    first = next(i for i, r in enumerate(rows) if r["rls"]["updated"])
    assert first == 519
    assert all(a["m3"] == b["m3"] for a, b in zip(control[:first+1], rows[:first+1]))
    assert control[first+1]["m3"] != rows[first+1]["m3"]
    assert rows[first+1]["parameter_feedback"]["source_cycle"] == 519


def test_prediction_jacobian_and_envelopes_use_same_immutable_snapshot(monkeypatch):
    active = dict(model=None, calls=0, cycles_with_feedback=set())
    original_update = m3_module.VehicleStateEKF.update
    original_step = m3_module.bicycle_step
    original_dynamics = m3_module.bicycle_dynamics

    def update(model, sample):
        active["model"] = model.nominal
        return original_update(model, sample)

    def step(state, speed, steer, dt, nominal):
        assert nominal is active["model"]
        active["calls"] += 1
        active["cycles_with_feedback"].add(nominal.cf_n_per_rad)
        return original_step(state, speed, steer, dt, nominal)

    def dynamics(state, speed, steer, nominal):
        assert nominal is active["model"]
        return original_dynamics(state, speed, steer, nominal)

    monkeypatch.setattr(m3_module.VehicleStateEKF, "update", update)
    monkeypatch.setattr(m3_module, "bicycle_step", step)
    monkeypatch.setattr(m3_module, "bicycle_dynamics", dynamics)
    runner = ParameterFeedbackRunner(enable_parameter_feedback=True)
    nominal = asdict(runner.settings.nominal)
    for _, sample, _ in islice(sensor_stream("clean_5a"), 550):
        row = runner.step(sample)
        model = row["parameter_feedback"]["model"]
        if model:
            for key in ("mass_kg", "inertia_kgm2", "lf_m", "lr_m", "steering_ratio"):
                assert model[key] == nominal[key]
    assert active["calls"] > 500
    assert len(active["cycles_with_feedback"]) > 2


@pytest.mark.parametrize("reason", [RLSReason.GATE_CLOSED, RLSReason.BOUNDS, RLSReason.OBSERVATION])
def test_skipped_or_rejected_updates_hold_last_accepted_ratios(reason, monkeypatch):
    runner = ParameterFeedbackRunner(enable_parameter_feedback=True)
    samples = [sample for _, sample, _ in islice(sensor_stream("clean_5a"), 522)]
    for sample in samples[:520]:
        last = runner.step(sample)
    assert last["rls"]["updated"]
    accepted = last["rls"]["theta"]
    original_p = last["rls"]["covariance"]
    monkeypatch.setattr(runner.rls, "update", lambda *args: runner.rls.result(reason))
    first = runner.step(samples[520])
    second = runner.step(samples[521])
    for row in (first, second):
        assert row["parameter_feedback"]["source_cycle"] == 519
        assert row["parameter_feedback"]["ratios_used_by_m3"] == pytest.approx(accepted)
        assert not row["rls"]["updated"]
        assert row["rls"]["covariance"] == original_p
        assert row["parameter_feedback"]["staged_for_next_prediction"] is None
        assert row["freeze_on_skip"]
    assert first["parameter_feedback"]["new_feedback_applied"]
    assert not second["parameter_feedback"]["new_feedback_applied"]


@pytest.mark.parametrize("reset", ["session", "sensor_epoch", "m3_epoch"])
@pytest.mark.parametrize("already_applied", [False, True])
def test_resets_clear_pending_and_held_feedback(reset, already_applied):
    runner = ParameterFeedbackRunner(enable_parameter_feedback=True)
    samples = [sample for _, sample, _ in islice(sensor_stream("clean_5a"), 523)]
    stop = 521 if already_applied else 520
    for sample in samples[:stop]:
        last = runner.step(sample)
    assert last["rls"]["updated"] and runner._pending is not None
    assert (runner._source is not None) == already_applied
    raw = samples[stop].raw
    new_fid = raw.frame_id
    epoch = 0
    if reset == "session":
        new_fid = replace(new_fid, session_id="new-session", cycle_id=0)
    elif reset == "sensor_epoch":
        new_fid = replace(new_fid, sensor_epoch=1, cycle_id=0)
    else:
        epoch = 1
    first_sample = replace(samples[stop], raw=replace(raw, frame_id=new_fid), m3_epoch=epoch)
    first = runner.step(first_sample)
    second_sample = replace(samples[stop+1], raw=replace(samples[stop+1].raw,
        frame_id=replace(new_fid, cycle_id=new_fid.cycle_id+1)), m3_epoch=epoch)
    second = runner.step(second_sample)
    for row in (first, second):
        f = row["parameter_feedback"]
        assert f["source"] is None and f["staged_for_next_prediction"] is None
        assert not f["new_feedback_applied"]
        assert f["accepted_ratio_snapshot"] == runner.rls.result().theta
        assert row["rls"]["update_count"] == 0
        if f["model"]:
            assert f["model"] == asdict(runner.settings.nominal)
    assert first["parameter_identity_reset"] and not second["parameter_identity_reset"]
    assert first["reset"] == ("m3_only" if reset == "m3_epoch" else "global")


def test_no_reference_access_in_either_causal_branch(clean_capture):
    class Forbidden:
        def __getitem__(self, key):
            raise AssertionError("reference read inside causal pair")

        def __iter__(self):
            raise AssertionError("reference iterated inside causal pair")

    poisoned = capture_pair((phase, sample, Forbidden()) for phase, sample, _
                            in islice(sensor_stream("clean_5a"), 560))
    for name in ("control", "candidate"):
        assert poisoned["traces"][name] == clean_capture["traces"][name][:560]


def test_independent_gates_coverage_loss_and_matched_scoring(clean_scores):
    control, candidate = (clean_scores["branches"][n] for n in ("control", "candidate"))
    assert control["coverage"]["m6_accepted_updates"] == 538
    assert candidate["coverage"]["m6_accepted_updates"] == 26
    assert candidate["last_update_t"] == 5.44
    first_reject = candidate["first_yaw_rejection"]
    assert first_reject["t"] == 5.45 and first_reject["nis"] > 25.
    assert candidate["tracking_10pct"] is None
    assert control["tracking_10pct"]["confirmed_t"] == 9.
    active = clean_scores["matched_comparisons"]["active"]
    assert active["time_frames"] == 600 and active["common_lateral_valid_frames"] == 50
    assert active["updates_both"] == 26 and active["updates_control_only"] == 506
    for name in ("control", "candidate"):
        assert clean_scores["branches"][name]["windows"]["active"]["errors"]["frames"] == 600
    assert clean_scores["matched_comparisons"]["active"]["common_valid_vy_error_mps"]["candidate"]["rms"] > .02
    assert all(r["freeze_on_skip"] for b in (control, candidate) for r in b["trace"])
