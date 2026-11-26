"""Offline adapter/coordinator tests; fixtures never fill Member A signal gaps."""

import csv
from dataclasses import fields, replace
import hashlib
import json
from pathlib import Path

import pytest

from benchmarks.m3_end_to_end import Score, audit_simulator, export_synthetic_fixture, rescore_capture, run_synthetic, synthetic_settings, synthetic_stream
from benchmarks.m3_pipeline import (
    EGO_COLUMNS, REFERENCE_COLUMNS, SIGNAL_UNITS, EgoSample, PipelineRunner,
    PipelineSettings, ReferenceSample, read_normalized_ego, read_references,
)
from vde.bias_feedback import CorrectionMode, FeedbackAction, FeedbackReason


def manifest(settings):
    return dict(schema="VDE_NORMALIZED_EGO_V1", coordinate_contract=settings.ekf.coordinate_contract,
                processing_period_s=.01, axes="COG_X_FORWARD_Y_LEFT_YAW_CCW",
                speed_semantics="BODY_LONGITUDINAL_AT_COG", steering_semantics="HANDWHEEL",
                units=dict(SIGNAL_UNITS), provenance={name: dict(role="production_ego", column="fixture_"+name)
                                                    for name in SIGNAL_UNITS})


def ego_row(sample):
    raw = sample.raw
    signals = dict(standstill=raw.ego.standstill, v=raw.ego.v, r=raw.ego.r, ax=raw.ax, ay=raw.ay,
                   delta_sw=sample.steering_wheel_angle,
                   **dict(zip(("v_fl", "v_fr", "v_rl", "v_rr"), raw.ego.wheels)))
    row = dict(session_id=raw.frame_id.session_id, sensor_epoch=raw.frame_id.sensor_epoch,
               m3_epoch=sample.m3_epoch, cycle_id=raw.frame_id.cycle_id, t=raw.t)
    for name, signal in signals.items():
        row[name] = str(signal.value).lower() if isinstance(signal.value, bool) else signal.value
        row[name+"_valid"] = str(signal.valid).lower()
        row[name+"_source_t"] = signal.source_t
    return row


def write_rows(path, columns, rows):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def test_settings_json_roundtrip():
    settings = synthetic_settings("straight")
    restored = PipelineSettings.from_dict(json.loads(json.dumps(settings.as_dict())))
    assert restored.as_dict() == json.loads(json.dumps(settings.as_dict()))


def test_normalized_adapter_roundtrip_and_runtime_equivalence(tmp_path):
    settings = synthetic_settings("straight")
    items = list(synthetic_stream("straight", samples=400))
    path = tmp_path/"ego.csv"
    write_rows(path, EGO_COLUMNS, [ego_row(item.ego) for item in items])
    decoded = list(read_normalized_ego(path, manifest(settings), settings))
    assert decoded == [item.ego for item in items]
    a, b = PipelineRunner(settings), PipelineRunner(settings)
    for item, sample in zip(items, decoded):
        expected, actual = a.step(item.ego), b.step(sample)
        assert expected.correction == actual.correction
        assert expected.estimate == actual.estimate
        assert expected.decision == actual.decision


@pytest.mark.parametrize("mutation", ["truth_column", "missing_freshness", "units", "provenance", "truth_provenance", "roadwheel"])
def test_adapter_rejects_ambiguous_or_truth_schema(tmp_path, mutation):
    settings = synthetic_settings("straight")
    metadata = manifest(settings)
    row = ego_row(next(synthetic_stream("straight")).ego)
    columns = list(EGO_COLUMNS)
    if mutation == "truth_column":
        row["vx_true_mps"] = 0.
        columns.append("vx_true_mps")
    elif mutation == "missing_freshness":
        columns.remove("v_source_t")
        del row["v_source_t"]
    elif mutation == "units":
        metadata["units"]["v"] = "km/h"
    elif mutation == "provenance":
        del metadata["provenance"]["standstill"]
    elif mutation == "truth_provenance":
        metadata["provenance"]["v"]["column"] = "vx_true_mps"
    else:
        metadata["steering_semantics"] = "ROADWHEEL"
    path = tmp_path/"ego.csv"
    write_rows(path, columns, [row])
    with pytest.raises(ValueError):
        list(read_normalized_ego(path, metadata, settings))


def test_missing_standstill_never_inferred_from_speed(tmp_path):
    settings = synthetic_settings("missing_standstill")
    items = list(synthetic_stream("missing_standstill", samples=100))
    path = tmp_path/"ego.csv"
    write_rows(path, EGO_COLUMNS, [ego_row(item.ego) for item in items])
    runner = PipelineRunner(settings)
    for sample in read_normalized_ego(path, manifest(settings), settings):
        result = runner.step(sample)
        assert result.estimate is None and not result.correction.initialization.valid_yaw_bias
        assert sample.raw.ego.standstill.value is None


def test_explicitly_unavailable_channels_stay_invalid(tmp_path):
    settings = synthetic_settings("straight")
    metadata = manifest(settings)
    metadata["provenance"]["ax"] = dict(role="unavailable", column=None)
    row = ego_row(next(synthetic_stream("straight")).ego)
    row.update(ax="", ax_valid="false", ax_source_t="")
    path = tmp_path/"ego.csv"
    write_rows(path, EGO_COLUMNS, [row])
    sample = next(read_normalized_ego(path, metadata, settings))
    assert sample.raw.ax.value is None and sample.raw.ax.valid is False
    row.update(ax=0., ax_valid="true", ax_source_t=0.)
    write_rows(path, EGO_COLUMNS, [row])
    with pytest.raises(ValueError, match="unavailable channel"):
        list(read_normalized_ego(path, metadata, settings))


def test_full_seed_feedback_hold_fallback_expiry_and_recovery():
    result = run_synthetic("feedback_outage", samples=500)
    counts, modes = result["counts"], result["correction_modes"]
    for mode in ("initial", "m3", "hold_m3", "initial_fallback", "passthrough"):
        assert modes["r:"+mode] > 0
    assert counts["seed_consumptions"] == 1
    assert counts["feedback_packets_withheld"] == 280
    assert result["expiry"]["r:hold_expired"] > 0
    assert counts["correction_equation_violations"] == 0
    assert counts["feedback_causality_violations"] == 0
    assert result["accuracy"]["beta_deg"]["rmse"] < .3


@pytest.mark.parametrize("case", ["straight", "constant_turn", "step_steer", "sine_steer", "source50"])
def test_matched_scenarios(case):
    result = run_synthetic(case, samples=400)
    counts = result["counts"]
    assert counts["lateral_valid"] > 150
    assert result["accuracy"]["beta_deg"]["rmse"] < .3
    assert result["accuracy"]["bias_degps"]["max_abs_error"] < .1
    for name in ("feedback_causality_violations", "correction_equation_violations", "future_information_violations",
                 "invalid_accelerometer_bias_publications", "numerical_failures", "feedback_headers_rejected"):
        assert counts[name] == 0


def test_50hz_source_and_seed_count_not_grid_count():
    result = run_synthetic("source50", samples=400)
    # Calibration reaches acceptance after independent observations; bootstrap
    # is excluded, and only moving supported sources correct M3 thereafter.
    assert result["counts"]["yaw_measurement_updates"] < 200
    assert result["counts"]["seed_consumptions"] == 1
    assert result["correction_modes"]["r:hold_m3"] > 0
    stream = iter(synthetic_stream("source50"))
    first, held = next(stream).ego, next(stream).ego
    assert first.raw.ego.v.source_t == held.raw.ego.v.source_t
    assert first.raw.ego.standstill.source_t == held.raw.ego.standstill.source_t
    assert first.raw.ego.wheels == held.raw.ego.wheels


def test_parameter_mismatch_exposes_false_bias_confidence():
    result = run_synthetic("parameter_mismatch", samples=800)
    assert result["model_match"] is False
    assert result["counts"]["yaw_bias_valid"] > 600
    # Deliberate negative control: do not retune/filter out this failure.
    assert result["accuracy"]["bias_degps"]["max_abs_error"] > .1


def test_noise_model_mismatch_is_reported_without_retuning():
    result = run_synthetic("high_noise", samples=400)
    assert not result["noise_model_match"]
    assert result["counts"]["yaw_measurement_updates"] < 400
    assert result["settings"]["ekf"]["yaw_variance"] == 1e-8


def test_dropout_stale_invalidity_and_recovery():
    result = run_synthetic("dropout_stale", samples=400)
    counts = result["counts"]
    assert counts["post_warmup_lateral_invalid"] > 0
    assert counts["invalid_raw_manufactured_values"] == 0
    assert counts["feedback_causality_violations"] == 0
    assert len(result["valid_recoveries"]) >= 3
    assert result["health"]["unsupported"] > 0
    assert counts["lateral_valid"]+counts["lateral_invalid"] == 400
    assert result["accuracy"]["beta_deg"]["scored_samples"] < counts["post_warmup_samples"]


def test_low_speed_and_moving_startup():
    low = run_synthetic("low_speed", samples=400)
    assert low["health"]["low_speed"] == 100
    assert low["counts"]["seed_consumptions"] == 0
    assert low["first_convergence"][0]["t"] >= 1.29
    moving = run_synthetic("moving_startup", samples=400)
    assert moving["initialization"] == [] and moving["counts"]["seed_consumptions"] == 0
    assert moving["first_convergence"][0]["t"] >= .29


@pytest.mark.parametrize("case,reset_name", [("global_reset", "global_starts"), ("m3_reset", "m3_only_starts")])
def test_reset_isolation_and_stale_packets(case, reset_name):
    settings = synthetic_settings(case)
    runner = PipelineRunner(settings)
    old_packet = None
    resets = 0
    for item in synthetic_stream(case, samples=500):
        result = runner.step(item.ego)
        if result.reset:
            resets += 1
            if old_packet is not None:
                decision = runner.m2.stage_feedback(old_packet)
                assert not decision.header_accepted
                assert decision.reason in (FeedbackReason.WRONG_SESSION, FeedbackReason.WRONG_M3_EPOCH)
        if result.estimate is not None:
            old_packet = result.estimate.feedback
    assert resets == 2


def test_step_never_uses_current_feedback_for_current_correction():
    runner = PipelineRunner(synthetic_settings("straight"))
    previous = None
    for item in synthetic_stream("straight", samples=160):
        out = runner.step(item.ego)
        if previous and previous.estimate and previous.estimate.feedback.r.action is FeedbackAction.ESTIMATE:
            assert out.correction.r.mode is CorrectionMode.M3
            assert out.correction.r.applied_offset == previous.estimate.total_yaw_bias_radps
        if out.estimate:
            assert out.estimate.feedback.not_before_cycle == item.ego.raw.frame_id.cycle_id+1
        previous = out


def test_causality_and_bounded_retained_state():
    a, b = (PipelineRunner(synthetic_settings("sine_steer")) for _ in range(2))
    prefix = []
    for i, item in enumerate(synthetic_stream("sine_steer", samples=1000)):
        actual = a.step(item.ego)
        if i < 200:
            other = b.step(item.ego)
            assert actual.correction == other.correction and actual.estimate == other.estimate
            prefix.append(actual.correction)
        counts = a.retained_counts()
        assert counts["frame_history"] <= 8 and counts["candidate_samples"] <= 21
        assert counts["pending_axes"] <= 3 and counts["active_axes"] <= 3
        assert counts.get("control_entries", 0) <= 2
    old = tuple(prefix)
    for item in list(synthetic_stream("sine_steer", samples=300))[200:]:
        raw = item.ego.raw
        yaw = replace(raw.ego.r, value=.01)
        b.step(replace(item.ego, raw=replace(raw, ego=replace(raw.ego, r=yaw))))
    assert tuple(prefix) == old


def test_truth_changes_scoring_only():
    settings = synthetic_settings("straight")
    a, b = PipelineRunner(settings), PipelineRunner(settings)
    scores = Score(), Score()
    for item in synthetic_stream("straight", samples=300):
        x, y = a.step(item.ego), b.step(item.ego)
        assert x.estimate == y.estimate and x.correction == y.correction
        scores[0].observe(item.ego, x, item.reference, a.retained_counts())
        fake_ref = replace(item.reference, vy_mps=100., beta_rad=1., yaw_bias_radps=1.)
        scores[1].observe(item.ego, y, fake_ref, b.retained_counts())
    assert scores[0].result()["accuracy"] != scores[1].result()["accuracy"]
    assert not any("ref" in f.name or "truth" in f.name for f in fields(EgoSample))


def test_reference_reader_separate_and_exact_time(tmp_path):
    path = tmp_path/"ref.csv"
    row = dict(session_id="synthetic", sensor_epoch=0, m3_epoch=0, cycle_id=0,
               t=0., vy_mps=0., beta_rad=0., yaw_bias_radps=.005)
    write_rows(path, REFERENCE_COLUMNS, [row])
    references = read_references(path)
    assert references[("synthetic", 0, 0, 0)].vy_mps == 0.
    item = next(synthetic_stream("straight"))
    runner = PipelineRunner(synthetic_settings("straight"))
    with pytest.raises(ValueError, match="reference identity/time"):
        Score().observe(item.ego, runner.step(item.ego), ReferenceSample(.1, 0., 0., 0.), runner.retained_counts())
    write_rows(path, REFERENCE_COLUMNS, [row, row])
    with pytest.raises(ValueError):
        read_references(path)


def test_timestamp_discontinuity_is_not_repaired():
    runner = PipelineRunner(synthetic_settings("moving_startup"))
    stream = iter(synthetic_stream("moving_startup"))
    runner.step(next(stream).ego)
    sample = next(stream).ego
    with pytest.raises(ValueError):
        runner.step(replace(sample, raw=replace(sample.raw, t=.02)))


def test_audit_does_not_promote_truth_to_ego(tmp_path):
    path = tmp_path/"incomplete.csv"
    path.write_text("time_s,segment_id,vx_true_mps,yaw_rate_measured_radps\n0,1,15,.005\n.01,1,15,.005\n", encoding="utf-8")
    audit = audit_simulator(tmp_path)
    artifact = audit["artifacts"][0]
    assert artifact["replay_status"] == "NOT_TESTED"
    assert "no production vehicle-speed channel" in artifact["blockers"]
    assert artifact["time_step_counts"] == {"0.01": 1}


def test_empty_validation_has_no_fabricated_metrics():
    with pytest.raises(ValueError, match="no ego samples"):
        Score().result()


def test_exported_fixture_is_explicit_and_separates_reference(tmp_path):
    directory = tmp_path/"fixture"
    export_synthetic_fixture(directory, samples=400, seed=71)
    settings = PipelineSettings.from_dict(json.loads((directory/"settings.json").read_text()))
    metadata = json.loads((directory/"manifest.json").read_text())
    samples = list(read_normalized_ego(directory/"ego.csv", metadata, settings))
    refs = read_references(directory/"reference.csv")
    assert len(samples) == len(refs) == 400
    assert samples[0].raw.ego.standstill.value is True
    assert metadata["origin"] == "independent_synthetic_fixture"
    with pytest.raises(FileExistsError):
        export_synthetic_fixture(directory, samples=400, seed=71)


def test_rescore_preserves_measured_latency_and_rejects_metric_drift(tmp_path):
    case = run_synthetic("dropout_stale", samples=400)
    case["counts"]["feedback_causality_violations"] = 6  # Old instrumentation defect.
    case["latency_ms"] = dict(p50=1., p95=20., p99=30., max=40.)
    case["counts"]["observed_10ms_overruns"] = 17
    no_feedback_case = run_synthetic("missing_standstill", samples=400)
    source = {name: hashlib.sha256(Path(name).read_bytes()).hexdigest() for name in (
        "vde/bias_removal.py", "vde/bias_feedback.py", "vde/state_estimator.py")}
    path = tmp_path/"capture.json"
    path.write_text(json.dumps(dict(synthetic_cases=[case, no_feedback_case], source_sha256=source)))
    corrected = rescore_capture(path)["synthetic_cases"][0]
    assert corrected["latency_ms"] == case["latency_ms"]
    assert corrected["counts"]["observed_10ms_overruns"] == 17
    assert corrected["counts"]["feedback_causality_violations"] == 0
    case["accuracy"]["beta_deg"]["rmse"] = 99.
    path.write_text(json.dumps(dict(synthetic_cases=[case, no_feedback_case], source_sha256=source)))
    with pytest.raises(ValueError, match="unexpected deterministic"):
        rescore_capture(path)
