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
from script.sim.config import load_inputs
from script.sim.run import run, simulate

CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs"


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
        rows = list(csv.DictReader(stream))
    np.testing.assert_allclose(
        [float(row["Steering wheel speed"]) for row in rows],
        np.degrees([state.omega_sw for state in states]), rtol=1e-8, atol=1e-10,
    )
    np.testing.assert_array_equal([float(row["t"]) for row in rows], np.arange(len(rows)) / 100)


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
    unknown = next(trace for trace in result["e-plot-2"]["figure"]["data"] if trace["name"] == "Unknown")
    assert "Unavailable · missing_input (omega_sw)" in unknown["text"]
    assert "Unavailable · non_finite (T_sens)" in unknown["text"]
    assert "warming_up (omega_sw) · 3 samples" in result["e-notice"]["children"]
    table = json.dumps(result["e-table"]["children"])
    assert "T_driver RMSE (Nm)" in table and "3947 paired samples" in table
    assert "3948/4001" in table and "38/900 reference hands-off samples" in table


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
