"""Portable Dash upload of a mixed hands-off/hands-on M10 run."""

import base64
import csv
import json
from pathlib import Path

import numpy as np
import pytest

from script.app import layout, online
from script.app.__main__ import create_app
from script.app.callbacks import _states
from script.app.override_scoring import event_metrics
from script.sim.config import load_inputs
from script.sim.run import run, simulate
from vde.hands_on_m10 import classify_replay

CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs"


def test_override_timing_ignores_short_effort_and_censors_unknown_release():
    torque = np.array([0, 1, -1, 1, 1, 1, 1, 1, 0.])
    run = dict(t=np.arange(9) / 100, T_driver=torque, driver_ego={"T_LKA": -np.ones(9)},
               override=np.array([0, 0, 0, 0, 0, 1, 1, 1, np.nan]))
    event, = event_metrics(run, np.array([0, 1, 1, 1, 1, 1, 1, 0, 0]))
    assert event["onset"] == pytest.approx(.04)
    assert event["since_effort"] == pytest.approx(.02)
    assert event["runs"] == 1 and event["tail"] is None


def test_learned_replay_cannot_use_future_samples_or_bridge_a_dropout():
    rng = np.random.default_rng(724)
    speed = np.sin(np.arange(240)*.03)
    torque = speed + rng.normal(0., .02, len(speed))
    qualified = np.ones(len(speed), dtype=bool)
    qualified[93:99] = False
    flags = classify_replay(torque, speed, qualified)
    assert np.all(flags[93:99] == -1)
    np.testing.assert_array_equal(flags[99:], classify_replay(torque[99:], speed[99:], qualified[99:]))
    for end in (1, 45, 97, 121, 193):
        np.testing.assert_array_equal(flags[:end], classify_replay(torque[:end], speed[:end], qualified[:end]))


def _upload(path):
    return "data:text/csv;base64," + base64.b64encode(path.read_bytes()).decode(), path.name


def _edit_csv(path, target, edit):
    with path.open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        with target.open("w", newline="", encoding="utf-8") as out:
            writer = csv.DictWriter(out, fieldnames=reader.fieldnames)
            writer.writeheader()
            for row in reader:
                edit(row)
                writer.writerow(row)


@pytest.fixture(scope="module")
def lane_keep(tmp_path_factory):
    folder = tmp_path_factory.mktemp("driver-ui")
    run(CONFIGS / "lane_keep.yaml", folder)
    return folder / "lane_keep"


def test_export_speed_is_the_instantaneous_closed_loop_state(lane_keep):
    config, vehicle, points = load_inputs(CONFIGS / "lane_keep.yaml")
    states, _ = simulate(config, vehicle, points)
    with (lane_keep / "lane_keep-ego.csv").open(newline="", encoding="utf-8") as stream:
        reader = csv.DictReader(stream)
        assert "driver_grip_ref" not in reader.fieldnames
        rows = list(reader)
    np.testing.assert_allclose(
        [float(row["Steering wheel speed"]) for row in rows],
        np.degrees([state.omega_sw for state in states]), rtol=1e-8, atol=1e-10,
    )
    np.testing.assert_array_equal([float(row["t"]) for row in rows], np.arange(len(rows)) / 100)
    with (lane_keep / "lane_keep-sim-truth.csv").open(newline="", encoding="utf-8") as stream:
        release = [row for row in csv.DictReader(stream) if 25 <= float(row["t"]) <= 25.32]
    assert {row["hands_on_ref"] for row in release} == {"0"}
    assert float(release[0]["driver_grip_ref"]) == pytest.approx(1.)
    assert float(release[-1]["driver_grip_ref"]) == pytest.approx(np.exp(-.32 / config.driver.tau_hands))


def test_driver_dash_upload_scores_paired_samples_and_shows_dropouts(lane_keep, tmp_path):
    ego = tmp_path / "lane_keep-dropout-ego.csv"
    truth = tmp_path / "lane_keep-sim-truth.csv"

    def edit_ego(row):
        if 12 <= float(row["t"]) < 12.30:
            row["Steering wheel speed"] = ""
        if 26 <= float(row["t"]) < 26.20:
            row["Steering torque"] = "invalid"

    def edit_truth(row):
        if float(row["t"]) == 10:
            row["T_driver_ref"] = ""

    _edit_csv(lane_keep / "lane_keep-ego.csv", ego, edit_ego)
    _edit_csv(lane_keep / "lane_keep-sim-truth.csv", truth, edit_truth)
    files = {f"o-{key}-file": _upload(path) for key, path in {
        "ego": ego, "truth": truth, "measured": lane_keep / "vehicle-measured.csv",
        "nominal": CONFIGS / "lane_keep-nominal.csv", "handwheel": lane_keep / "vehicle-handwheel.csv",
    }.items()}

    app = create_app()
    client = app.server.test_client()
    assert client.get("/").status_code == 200
    keys = [layout.upload_id("o", key, "file") for key, _, _ in layout.O_FILES] + ["o-nominal-file"]
    state = [
        dict(id=s.component_id, property=s.component_property,
             value=files.get(s.component_id["index"], (None, None))[0 if s.component_property == "contents" else 1])
        for s in _states(keys)
    ]
    state += [dict(id="a-nominal", property="data", value=None),
              dict(id="o-backend", property="value", value="integrated"),
              dict(id="o-imu-rate", property="value", value=50)]
    state += [dict(id=key, property="value", value=value) for key, _, value in layout.O_THRESHOLDS]
    callback = next(key for key in app.callback_map if "e-plot-0.figure" in key and "b-plot-0.figure" in key)
    response = client.post("/_dash-update-component", json=dict(
        output=callback, outputs=[dict(zip(("id", "property"), item.split(".")))
                                  for item in callback.strip(".").split("...")],
        inputs=[dict(id="o-run", property="n_clicks", value=1)], state=state, changedPropIds=["o-run.n_clicks"],
    ))
    assert response.status_code == 200
    result = response.get_json()["response"]
    assert not result["e-error"]["children"]
    assert [trace["name"] for trace in result["e-plot-0"]["figure"]["data"]] == ["T_driver estimate", "T_driver_ref"]
    assert any(trace["name"] == "T_driver_ecu" for trace in result["e-plot-1"]["figure"]["data"])
    assert any(trace["name"] == "Simulated grip (0–1)" for trace in result["e-plot-2"]["figure"]["data"])
    unknown = next(trace for trace in result["e-plot-2"]["figure"]["data"] if trace["name"] == "Unknown")
    assert "Unavailable · missing_input (omega_sw)" in unknown["text"]
    assert "Unavailable · non_finite (T_sens)" in unknown["text"]
    assert "warming_up (omega_sw) · 3 samples" in result["e-notice"]["children"]
    table = json.dumps(result["e-table"]["children"])
    assert "T_driver RMSE (Nm)" in table and "3947 paired samples" in table
    assert "3948/4001" in table and "3/900 reference hands-off samples" in table
    assert "False hands-off rate" in table and "30 ms max (1/1 detected)" in table
    assert "M9 · M10 100 Hz" in result["e-notice"]["children"]
    assert "Unknown" in result["e-plot-3"]["figure"]["layout"]["annotations"][0]["text"]


def test_override_ui_estimates_without_truth_and_scores_independent_schedule(tmp_path):
    run(CONFIGS / "driver_override.yaml", tmp_path)
    folder = tmp_path / "driver_override"
    ego = folder / "driver_override-ego.csv"
    with ego.open(newline="") as stream:
        columns = csv.DictReader(stream).fieldnames
    assert "Applied LKA overlay torque (Nm)" in columns and "override_ref" not in columns

    def evaluate(truth):
        result = online.run_online(_upload(ego), None, truth, None, _upload(folder/"vehicle-measured.csv"),
                                   _upload(CONFIGS/"lane_keep-nominal.csv"), None, online.Thresholds(),
                                   handwheel=_upload(folder/"vehicle-handwheel.csv"))
        assert not result.error
        return result.tabs["e"]

    no_ref = evaluate(None)
    scored = evaluate(_upload(folder/"driver_override-sim-truth.csv"))
    predicted, reference = scored.figures[3].data
    np.testing.assert_array_equal(no_ref.figures[3].data[0].y, predicted.y)
    assert predicted.y[0] == -1
    t = np.asarray(predicted.x)
    for start in (10, 21):
        during = predicted.y[(t >= start) & (t < start+3)]
        first = np.flatnonzero(during == 1)[0]
        assert first <= 50
        assert np.all(during[first:] == 1)
        # The simulated driver returns to the centre abruptly in this demo.
        assert predicted.y[np.searchsorted(t, start+3.1)] == 0
    assert np.all(reference.y[(t>=10) & (t<13)] == 1)
    assert not np.any(predicted.y[(t>=2) & (t<10)] == 1)


def test_undeclared_calibration_keeps_driver_unavailable(lane_keep, tmp_path):
    ego = tmp_path / "short-ego.csv"
    ego.write_bytes(b"\n".join((lane_keep / "lane_keep-ego.csv").read_bytes().splitlines()[:11]) + b"\n")
    calibration = tmp_path / "bad-calibration.csv"
    calibration.write_text("parameter,value,source\nJ_sw,0.03,unknown\n", encoding="utf-8")
    out = online.run_online(_upload(ego), None, None, None, _upload(lane_keep / "vehicle-measured.csv"),
                            _upload(CONFIGS / "lane_keep-nominal.csv"), None, online.Thresholds(),
                            handwheel=_upload(calibration))
    assert not out.error
    assert "Integrated online B" in out.tabs["b"].notice
    assert "Unavailable · incompatible closed-loop steering calibration source" in out.tabs["e"].notice
    assert "Unknown" in out.tabs["e"].notice
