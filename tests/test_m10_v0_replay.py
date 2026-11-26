"""Focused v0 adapter/integration tests. Handoff is local, ignored input data.

When the external handoff is absent, dataset-dependent tests report an explicit
skip. No synthetic data is silently substituted for a Member A scenario.
"""

import csv
from dataclasses import replace
import hashlib
import json
from math import pi
from pathlib import Path

import pytest

import benchmarks.m10_v0_replay as replay
from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m3_pipeline import PipelineRunner


@pytest.fixture(scope="module")
def handoff():
    if not (replay.DEFAULT_HANDOFF/"out"/"straight_s42"/"ego.csv").is_file():
        pytest.skip("external M10 v0 handoff not installed; no fabricated replay")
    return replay.DEFAULT_HANDOFF


@pytest.fixture
def excerpt(tmp_path, handoff):
    src = handoff/"out"/"straight_s42"
    meta = json.loads((src/"meta.json").read_text())
    n = 120
    for name in ("ego.csv", "gt.csv", "truth.csv"):
        with (src/name).open(newline="", encoding="utf-8-sig") as stream:
            rows = list(csv.reader(stream))[:n+1]
        with (tmp_path/name).open("w", newline="", encoding="utf-8") as stream:
            csv.writer(stream).writerows(rows)
    (tmp_path/"nominal_params.csv").write_bytes((src/"nominal_params.csv").read_bytes())
    meta["grid"].update(rows=n, t_last=1.19)
    meta["phases"] = [dict(name="first", t_start=0., t_end=.9), dict(name="second", t_start=.9, t_end=1.19)]
    for name in meta["sha256"]:
        meta["sha256"][name] = hashlib.sha256((tmp_path/name).read_bytes()).hexdigest()
    (tmp_path/"meta.json").write_text(json.dumps(meta))
    return tmp_path


def modify_meta(directory, change):
    path = directory/"meta.json"
    meta = json.loads(path.read_text())
    change(meta)
    path.write_text(json.dumps(meta))


def observations(directory):
    return list(replay.normalized_observations(directory, replay.read_contract(directory),
                                               replay.settings_for_run(directory).ekf.coordinate_contract))


def test_units_original_timestamps_and_freshness(excerpt):
    obs = observations(excerpt)
    assert obs[0].ego.raw.ego.r.value == pytest.approx(.25*pi/180)
    assert obs[1].ego.raw.ego.r.value == pytest.approx(.11*pi/180)
    assert obs[0].ego.raw.ego.standstill.value is True
    assert obs[1].ego.raw.ego.v.source_t == 0.
    assert obs[1].ego.raw.ego.r.source_t == .01
    assert obs[2].ego.raw.ego.v.source_t == .02
    assert dict(obs[1].fresh)["v"] is False
    assert dict(obs[2].fresh)["v"] is True  # Equal zero value still a NEW source.
    assert all(dict(o.fresh)["r"] for o in obs)


def test_conversion_at_moving_sample_and_ratio_once(handoff):
    directory = handoff/"out"/"circle_lin_s42"
    obs = observations(directory)[2000]
    with (directory/"ego.csv").open(newline="") as stream:
        row = list(csv.DictReader(stream))[2000]
    assert obs.ego.raw.ego.v.value == pytest.approx(float(row["Vehicle speed"])/3.6)
    assert obs.ego.steering_wheel_angle.value == pytest.approx(float(row["Steering wheel angle"])*pi/180)
    assert obs.ego.steering_wheel_angle.value > 1.  # 60 deg handwheel, not road angle.
    assert replay.read_nominal(directory).steering_ratio == 16.


def test_nominal_csv_is_only_vehicle_parameter_source(excerpt):
    before = replay.settings_for_run(excerpt)
    modify_meta(excerpt, lambda m: m["config"].update(vehicle=dict(m=-999, Cf=1), faults=dict(b_r_deg_s=999)))
    after = replay.settings_for_run(excerpt)
    assert after == before
    assert after.nominal.inertia_kgm2 == 2800.
    assert after.nominal.lr_m == 1.6
    assert after.nominal.cr_n_per_rad == 100000.
    baseline = synthetic_settings("straight")
    assert replace(after, nominal=baseline.nominal) == baseline


def test_runtime_adapter_never_opens_reference_files(excerpt, monkeypatch):
    original = Path.open
    def guarded(path, *args, **kwargs):
        assert path.name not in ("gt.csv", "truth.csv"), "reference read at runtime boundary"
        return original(path, *args, **kwargs)
    monkeypatch.setattr(Path, "open", guarded)
    settings = replay.settings_for_run(excerpt)
    runner = PipelineRunner(settings)
    for item in observations(excerpt):
        runner.step(item.ego)


@pytest.mark.parametrize("mutation", ["latency", "unit", "first_update", "cadence", "convention", "sampling"])
def test_unsupported_metadata_fails_closed(excerpt, mutation):
    def change(meta):
        signal = meta["signals"]["Vehicle speed"]
        if mutation == "latency":
            signal["latency_s"] = .01
        elif mutation == "unit":
            signal["unit"] = "m/s"
        elif mutation == "first_update":
            signal["first_update_t"] = .01
        elif mutation == "cadence":
            signal["update_every_rows"] = 3
        elif mutation == "sampling":
            meta["sampling"] = "unspecified"
        else:
            meta["conventions"]["vehicle_speed"] = "GT speed magnitude"
    modify_meta(excerpt, change)
    with pytest.raises(ValueError):
        replay.read_contract(excerpt)


@pytest.mark.parametrize("mutation", ["held", "timestamp", "flag", "extra_truth"])
def test_invalid_data_not_repaired(excerpt, mutation):
    path = excerpt/"ego.csv"
    with path.open(newline="") as stream:
        reader = csv.DictReader(stream)
        fields, rows = list(reader.fieldnames), list(reader)
    if mutation == "held":
        rows[1]["Vehicle speed"] = "1"
    elif mutation == "timestamp":
        rows[1]["t"] = ".015"
    elif mutation == "flag":
        rows[0]["Standstill"] = "2"
    else:
        fields.append("vx_ref")
        for row in rows:
            row["vx_ref"] = "15"
    with path.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    with pytest.raises(ValueError):
        observations(excerpt)


def test_nonfinite_measurement_stays_invalid(excerpt):
    path = excerpt/"ego.csv"
    text = path.read_text().replace(
        "0.00,0.00,0.00,0.00,0.00,0.00,1,-0.02,-0.07,0.25,0.0",
        "0.00,0.00,0.00,0.00,0.00,0.00,1,-0.02,-0.07,nan,0.0")
    path.write_text(text)
    sample = observations(excerpt)[0].ego
    assert sample.raw.ego.r.valid is False and sample.raw.ego.r.value is None
    result = PipelineRunner(replay.settings_for_run(excerpt)).step(sample)
    assert not result.correction.r.sample_valid and result.correction.r.corrected_value is None


def test_scoring_occurs_only_after_all_runtime_frames(excerpt, monkeypatch):
    count = 0
    original_step, original_scoring = PipelineRunner.step, replay.scoring_data
    def step(self, sample, **kwargs):
        nonlocal count
        count += 1
        return original_step(self, sample, **kwargs)
    def scoring(*args):
        assert count == 120
        return original_scoring(*args)
    monkeypatch.setattr(PipelineRunner, "step", step)
    monkeypatch.setattr(replay, "scoring_data", scoring)
    result = replay.replay(excerpt)
    assert result["initialization"]["t"] == .72
    assert result["initialization"]["bias_degps"] == pytest.approx(.3222222222222222)
    assert result["overall"]["counts"]["seed_consumptions"] == 1


def test_reference_changes_do_not_change_runtime_results(excerpt, monkeypatch):
    before = replay.replay(excerpt)
    original = replay.scoring_data
    def shifted(*args):
        refs, diagnostics = original(*args)
        return [replace(r, yaw_bias_radps=1., vy_mps=99.) for r in refs], diagnostics
    monkeypatch.setattr(replay, "scoring_data", shifted)
    after = replay.replay(excerpt)
    assert before["m3_reasons"] == after["m3_reasons"]
    assert before["overall"]["health"] == after["overall"]["health"]
    assert before["overall"]["correction_modes"] == after["overall"]["correction_modes"]
    assert before["initialization"]["bias_radps"] == after["initialization"]["bias_radps"]
    assert before["initialization"]["error_degps_scoring_only"] != after["initialization"]["error_degps_scoring_only"]


@pytest.mark.parametrize("run", replay.RUNS)
def test_real_handoff_full_pipeline_integrity(handoff, run):
    result = replay.replay(handoff/"out"/run)
    counts = result["overall"]["counts"]
    assert counts["samples"] == (6001 if run == "straight_s42" else 9601)
    assert result["fresh_counts"]["v"] == (counts["samples"]+1)//2
    assert result["fresh_counts"]["r"] == counts["samples"]
    assert result["distinct_sources"]["v"] == result["fresh_counts"]["v"]
    assert counts["lateral_valid"] > 0 and counts["lateral_invalid"] > 0
    assert counts["ax_bias_approved"] == counts["ay_bias_approved"] == 0
    for counter in ("correction_equation_violations", "feedback_causality_violations",
                    "future_information_violations", "invalid_accelerometer_bias_publications"):
        assert counts.get(counter, 0) == 0
        assert all(p["counts"].get(counter, 0) == 0 for p in result["phases"].values())
    assert all(info["matches_declared_hash"] for name, info in result["files"].items() if name != "meta.json")
    assert sum(p["counts"]["samples"] for p in result["phases"].values()) == counts["samples"]


def test_bias_provenance_survives_scoring_phase_boundary():
    # Independent synthetic control exercises the scorer even when an M10
    # phase happens to start with an expired rather than active bias packet.
    from benchmarks.m3_end_to_end import synthetic_stream
    from benchmarks.m3_end_to_end import Score
    runner = PipelineRunner(synthetic_settings("straight"))
    global_score, phase = Score(warmup_s=0.), Score(warmup_s=0.)
    for item in synthetic_stream("straight", samples=150):
        out = runner.step(item.ego)
        global_score.observe(item.ego, out, item.reference, runner.retained_counts())
        if item.ego.raw.t >= 1.:
            phase._approved_packets = global_score._approved_packets
            phase.observe(item.ego, out, item.reference, runner.retained_counts())
    assert phase.result()["counts"]["feedback_causality_violations"] == 0


def test_common_valid_comparison_keeps_invalid_denominator_explicit():
    from benchmarks.m3_pipeline import ReferenceSample
    from types import SimpleNamespace
    ref = ReferenceSample(0., 0., 0., 0.)
    valid = SimpleNamespace(lateral_valid=True, yaw_bias_valid=True, vy_mps=.1,
                            sideslip_rad=.001, total_yaw_bias_radps=.002)
    result = replay.common_circle_scores([(ref, valid), (replace(ref, t=.01), valid)],
                                         [(ref, valid), (replace(ref, t=.01), None)])
    assert result["linear"]["vy_mps"]["n"] == result["pacejka"]["vy_mps"]["n"] == 1
    assert result["linear"]["vy_mps"]["rmse"] == pytest.approx(.1)
    empty = replay.common_circle_scores([(ref, valid)], [(ref, None)])
    assert empty["linear"]["beta_deg"]["rmse"] is None


def test_common_valid_comparison_never_interpolates():
    from benchmarks.m3_pipeline import ReferenceSample
    with pytest.raises(ValueError):
        replay.common_circle_scores([(ReferenceSample(0., 0., 0., 0.), None)],
                                    [(ReferenceSample(.01, 0., 0., 0.), None)])
