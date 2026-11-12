"""Synthetic handoff format tests, never substituted for the external M10 run."""

import csv
from dataclasses import asdict
import json

import pytest

from benchmarks.m10_v0_replay import CHANNELS, RUNS
from benchmarks.m5_m10_replay import experimental_settings, main, replay_handoff, write_summary
from benchmarks.m5_synthetic import diagnostic_regression


@pytest.fixture
def handoff(tmp_path):
    root = tmp_path/"SYNTHETIC_HANDOFF_TEST_ONLY"
    root.mkdir()
    (root/"README_DATA.md").write_text("Synthetic format test, not Member A data")
    (root/"load_min.py").write_text("# Not executed")
    for name, length in zip(RUNS, (4, 6, 8)):
        directory = root/"out"/name
        directory.mkdir(parents=True)
        meta = dict(generator="m10-v0.1", run_id="SYNTHETIC-"+name,
                    grid=dict(dt_s=.01, t_first=0., rows=length, t_last=(length-1)*.01),
                    conventions={
                        "frame": "ISO 8855 body frame at CoG: x forward, y left, z up",
                        "vehicle_speed": "mean of rear wheel speeds = longitudinal velocity vx at the rear axle (= vx at CoG), >= 0, NOT |v|",
                        "steering_wheel_angle": "+ = left (CCW); road-wheel angle delta = SWA / steering_ratio",
                        "sensor_location": "all inertial sensors at the CoG",
                        "lateral_acceleration": "+ = to the left; specific force at CoG (flat road: no gravity term)"},
                    sampling="Every ego signal is the sensor reading at exactly t of its update row (no latency). Rows between updates repeat the last value (zero-order hold). Noise is drawn once per real sample, so held rows are exact repeats.",
                    signals={})
        for channel, column, unit, _ in CHANNELS:
            every = 2 if column in ("v", "standstill", "v_fl", "v_fr", "v_rl", "v_rr") else 1
            meta["signals"][channel] = dict(update_every_rows=every, rate_hz=100/every,
                first_update_t=0., latency_s=0., update_rows=f"round(t/0.01) % {every} == 0", unit=unit)
        (directory/"meta.json").write_text(json.dumps(meta))
        with (directory/"ego.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=["t"]+[c[0] for c in CHANNELS])
            writer.writeheader()
            for k in range(length):
                writer.writerow(dict(t=k*.01, **{c[0]: (1 if c[1] == "standstill" else 0.) for c in CHANNELS}))
        with (directory/"nominal_params.csv").open("w", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(["parameter", "value", "unit", "source"])
            for parameter, value, unit in [("m",1650.,"kg"),("Iz",2700.,"kg*m^2"),("lf",1.2,"m"),("lr",1.5,"m"),
                ("Cf",80000.,"N/rad (front axle, both tyres)"),("Cr",95000.,"N/rad (rear axle, both tyres)"),("steering_ratio",16.,"-")]:
                writer.writerow([parameter,value,unit,"simulator_nominal"])
        # These bytes are audited only, never parsed/scored by M5 runtime.
        (directory/"gt.csv").write_text("not runtime inputs")
        (directory/"truth.csv").write_text("not runtime inputs")
    return root


def test_scenario_isolation_and_prerequisites(handoff):
    result = replay_handoff(handoff)
    assert result["replay_status"] == "completed"
    assert [s["summary"]["total_cycles"] for s in result["scenarios"]] == [4, 6, 8]
    for scenario in result["scenarios"]:
        summary = scenario["summary"]
        n = summary["total_cycles"]
        assert summary["final_open"] == 0 and summary["final_closed"] == n
        assert summary["open_rate"] == 0. and summary["closed_rate"] == 1.
        assert sum(summary["final_reasons"].values()) == n
        assert summary["adapter_prerequisites"]["fr_c4_ay_correction_unavailable"] == n
        assert summary["observations_admitted"] == 0
        assert summary["window_warmup_cycles"] == 0  # Not reached, not false warm-up.


def test_timing_separate_from_admitted_and_metrics_unavailable(handoff):
    summary = replay_handoff(handoff, (RUNS[0],))["scenarios"][0]["summary"]
    assert summary["source_timing"]["speed"] == dict(first=1, advance=1, hold=2)
    assert summary["source_timing"]["yaw"] == dict(first=1, advance=3)
    assert summary["source_timing"]["vy_evidence"] == dict(unavailable=4)
    for metric in summary["metrics"].values():
        assert metric == dict(evaluated=0, unavailable=4, min=None, max=None, mean=None)


def test_missing_handoff_is_pending_not_zero_cycle_success(tmp_path):
    result = replay_handoff(tmp_path/"missing")
    assert result["replay_status"] == "pending" and not result["handoff"]["installed"]
    assert len(result["scenarios"]) == 3
    assert all(s["summary"] is None and s["missing_files"] for s in result["scenarios"])


def test_deterministic_json(handoff, tmp_path):
    a, b = tmp_path/"a.json", tmp_path/"b.json"
    write_summary(a, replay_handoff(handoff))
    write_summary(b, replay_handoff(handoff))
    assert a.read_bytes() == b.read_bytes()
    assert b"NaN" not in a.read_bytes()


def test_profile_is_original_2b(handoff):
    result = replay_handoff(handoff, (RUNS[1],))
    temporal, richness = experimental_settings()
    assert result["m5_profile"]["richness"] == asdict(richness)
    assert result["m5_profile"]["temporal"] == asdict(temporal)
    assert richness.min_variation == .1
    settings = result["scenarios"][0]["settings"]
    assert settings["ekf"]["yaw_variance"] == 1e-8 and settings["start_mode"] == "wait_for_seed"


@pytest.mark.parametrize("mutation", ["contract", "hash", "hold"])
def test_invalid_handoff_rejected(handoff, mutation):
    directory = handoff/"out"/RUNS[0]
    meta = json.loads((directory/"meta.json").read_text())
    if mutation == "contract":
        meta["grid"]["dt_s"] = .02
    elif mutation == "hash":
        meta["sha256"] = {"ego.csv": "bad"}
    else:
        with (directory/"ego.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        rows[1]["Vehicle speed"] = "1"
        with (directory/"ego.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
    (directory/"meta.json").write_text(json.dumps(meta))
    result = replay_handoff(handoff, (RUNS[0],))
    assert result["replay_status"] == "incomplete"
    assert result["scenarios"][0]["status"] == "invalid"
    assert result["scenarios"][0]["summary"] is None


def test_corrected_synthetic_regression_separate():
    control = diagnostic_regression()
    assert "NOT_M10" in control["label"]
    summary = control["summary"]
    assert summary["final_open"] == 5 and summary["final_closed"] == 4
    assert summary["final_reasons"]["window_warmup"] == 1
    assert summary["final_reasons"]["dwell_pending"] == 2
    assert summary["evidence_clear_events"] == 1
    assert control["sequence"][-1] == dict(cycle=8, gate_open=False, reason="input_status", observations=0)


def test_cli_pending_writes_json(tmp_path, monkeypatch):
    output = tmp_path/"capture.json"
    monkeypatch.setattr("sys.argv", ["m5_m10_replay", "--handoff", str(tmp_path/"absent"),
                                    "--scenario", RUNS[0], "--output", str(output)])
    assert main() == 2
    result = json.loads(output.read_text())
    assert result["replay_status"] == "pending" and len(result["scenarios"]) == 1
