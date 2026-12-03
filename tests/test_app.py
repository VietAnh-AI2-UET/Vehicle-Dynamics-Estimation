"""Checks for the M11 Dash app: Run logic on real files, table rules, and one real HTTP callback."""

import base64
import csv
import json
from pathlib import Path

import numpy as np
import pytest

from script.app import layout, online, simulator_run, tables, uploads
from script.app.__main__ import create_app
from script.app.callbacks import _states, run_a, run_closed_loop, run_d, start_line
from script.sim.join import join
from script.sim.run import run as run_sim

ROOT = Path(__file__).resolve().parents[1]


def _upload(path: Path) -> tuple[str, str]:
    """A file as ``dcc.Upload`` sends it: (data URL, file name)."""
    return "data:text/csv;base64," + base64.b64encode(path.read_bytes()).decode(), path.name


@pytest.fixture(scope="module")
def circle(tmp_path_factory) -> Path:
    out = tmp_path_factory.mktemp("sim")
    run_sim(ROOT / "script" / "sim" / "configs" / "circle.yaml", out)
    return out / "circle"


# ---------- run_a (online) ----------

def _nominal_file(folder: Path) -> Path:
    path = folder / "nominal-set.csv"
    path.write_text("parameter,value\nCf0,80000\nCr0,90000\nIz,2800\n")
    return path


def test_run_a_online_on_simulator_circle(circle, tmp_path):
    out = run_a([_upload(circle / "circle-ego.csv")], _upload(circle / "vehicle-measured.csv"),
                _upload(_nominal_file(tmp_path)), _upload(circle / "vehicle-reference.csv"))
    assert out.error == ""
    rows = {r["Parameter"]: r for r in out.rows}
    assert rows["m"]["Tier"] == "Measured"
    assert "Cf" not in rows and "K_us" not in rows  # table shows only what the filter learns
    assert rows["k"]["Tier"] == "Reference"  # reference k = reference Cf0 / prior Cf0 = 1 here
    assert rows["i_s"]["Tier"] == "Reference"  # steering_ratio row of the sim reference
    assert rows["delta_off (rad)"]["Error %"].endswith("(abs)")  # true offset is 0: absolute error
    assert all(rows[n]["Status"] in ("Pass", "Fail") for n in ("k", "i_s", "delta_off (rad)"))
    assert out.figures[0].layout.annotations[0].text.startswith("k ")  # k plotted, not Cf / Cr
    assert len(out.figures) == 2
    assert set(out.nominal) == {"Cf0", "Cr0", "Iz"}  # start values for Sidebar O


def test_run_a_hand_prior_wins_over_file(circle, tmp_path):
    up = [_upload(circle / "circle-ego.csv")]
    out = run_a(up, _upload(circle / "vehicle-measured.csv"), _upload(_nominal_file(tmp_path)), None, Cf0=40000, Cr0=45000)
    k = float(next(r for r in out.rows if r["Parameter"] == "k")["Estimate"].split(" ±")[0])
    assert out.nominal["Cf0"] == pytest.approx(k * 40000, rel=1e-3)


def test_joined_drive_log_splits_back_into_its_segments(circle, tmp_path):
    a, b = tmp_path / "ld01_x-ego.csv", tmp_path / "ld02_y-ego.csv"
    for p in (a, b):
        p.write_bytes((circle / "circle-ego.csv").read_bytes())
    joined = join([a, b], tmp_path / "long_drive" / "long_drive-ego.csv")
    with joined.open() as f:
        rows = list(csv.reader(f))
    with (circle / "circle-ego.csv").open() as f:
        n = sum(1 for _ in f) - 1
    assert rows[0][-1] == "Segment" and len(rows) == 1 + 2 * n
    t = np.array([float(r[0]) for r in rows[1:]])
    assert np.all(np.diff(t) > 0)  # time runs on across the join
    pieces = uploads.split_segments(_upload(joined))
    assert [name for _, name in pieces] == ["ld01_x-ego.csv", "ld02_y-ego.csv"]
    first = base64.b64decode(pieces[0][0].split(",", 1)[1]).decode().splitlines()
    assert "Segment" not in first[0] and len(first) == 1 + n
    plain = _upload(circle / "circle-ego.csv")
    assert uploads.split_segments(plain) == [plain] and uploads.split_segments(None) == []


def test_join_leaves_a_column_empty_where_a_segment_lacks_it(tmp_path):
    a, b = tmp_path / "s1" / "s1-sim-truth.csv", tmp_path / "s2" / "s2-sim-truth.csv"
    for p, text in ((a, "t,x\n0,1\n0.01,2\n"), (b, "t,x,y\n0,3,9\n0.01,4,9\n")):
        p.parent.mkdir()
        p.write_text(text)
    rows = join([a, b], tmp_path / "out.csv").read_text().splitlines()
    assert rows == ["t,x,y,Segment", "0.0,1,,s1", "0.01,2,,s1", "0.02,3,9,s2", "0.03,4,9,s2"]


def test_run_a_on_one_joined_log_resets_at_each_segment(circle, tmp_path):
    a, b = tmp_path / "ld01_x-ego.csv", tmp_path / "ld02_y-ego.csv"
    for p in (a, b):
        p.write_bytes((circle / "circle-ego.csv").read_bytes())
    joined = join([a, b], tmp_path / "long_drive-ego.csv")
    out = run_a(uploads.split_segments(_upload(joined)), _upload(circle / "vehicle-measured.csv"),
                _upload(_nominal_file(tmp_path)), None)
    once = run_a([_upload(a)], _upload(circle / "vehicle-measured.csv"), _upload(_nominal_file(tmp_path)), None)
    assert out.error == ""
    end = lambda o: max(o.figures[0].data[0].x)  # noqa: E731 - drive time at the last sample
    assert end(out) == pytest.approx(2 * end(once), rel=0.01)


def test_run_a_repeat_feeds_the_drive_again(circle, tmp_path):
    args = ([_upload(circle / "circle-ego.csv")], _upload(circle / "vehicle-measured.csv"),
            _upload(_nominal_file(tmp_path)), None)
    once, twice = run_a(*args), run_a(*args, repeat=2)
    end = lambda out: max(out.figures[0].data[0].x)  # noqa: E731 - drive time at the last sample
    assert end(twice) == pytest.approx(2 * end(once), rel=0.01)
    assert "repeat" in run_a(*args, repeat=0).error
    assert "repeat" in run_a(*args, repeat=1.5).error


def test_run_a_needs_measured_and_prior(circle):
    assert "measured" in run_a([_upload(circle / "circle-ego.csv")], None, None, None).error
    out = run_a([_upload(circle / "circle-ego.csv")], _upload(circle / "vehicle-measured.csv"), None, None)
    assert "Cf0" in out.error and out.figures == []
    assert "segment" in run_a([None], _upload(circle / "vehicle-measured.csv"), None, None).error


def test_run_a_missing_column_is_named(tmp_path, circle):
    bad = tmp_path / "bad-ego.csv"
    bad.write_text("t,Vehicle speed\n0,36\n0.01,36\n")
    out = run_a([_upload(bad)], _upload(circle / "vehicle-measured.csv"), _upload(_nominal_file(tmp_path)), None)
    assert "delta_sw" in out.error


# ---------- run_closed_loop ----------

def test_run_closed_loop_on_simulator_lane_keep(tmp_path):
    run_sim(ROOT / "script" / "sim" / "configs" / "lane_keep.yaml", tmp_path)
    out = run_closed_loop(_upload(tmp_path / "lane_keep" / "lane_keep-closed-loop.csv"))
    assert out.error == ""
    assert [tr.name for tr in out.figures[0].data] == ["T_driver_model", "T_EPS"]
    assert [tr.name for tr in out.figures[1].data] == ["lateral_offset"]


def test_run_closed_loop_errors(tmp_path):
    assert "no closed-loop file" in run_closed_loop(None).error
    bad = tmp_path / "bad.csv"
    bad.write_text("t,T_EPS\n0,0\n")
    assert "T_driver_model" in run_closed_loop(_upload(bad)).error


# ---------- run_d (online) ----------

def test_run_d_online_on_simulator_circle(circle):
    out = run_d([_upload(circle / "circle-ego.csv")], {"step": None}, 10.0, 500, 0)
    assert out.error == ""
    assert "T_req" in out.notice  # FR-U12: no T_req → motor torque
    assert [r["Parameter"] for r in out.rows] == ["K_lat (m/s² per u)", "u_fr"]
    assert all(r["Tier"] == "No reference" for r in out.rows)  # no gt / truth given
    assert len(out.figures) == 2


def test_run_d_scores_against_clean_simulator_reference(circle):
    names = ("circle-gt.csv", "circle-sim-truth.csv")
    refs = tuple(map(list, zip(*[_upload(circle / n) for n in names])))
    out = run_d([_upload(circle / "circle-ego.csv")], {}, 10.0, 500, 0, refs=refs)
    assert out.error == ""
    rows = {r["Parameter"]: r for r in out.rows}
    assert rows["K_lat (m/s² per u)"]["Tier"] == "Reference"
    # circle turns one way only: buckets never fill, no fit, no prior → reference shown, nothing scored
    assert rows["K_lat (m/s² per u)"]["Status"] == "" and rows["K_lat (m/s² per u)"]["Error %"] == "—"


def test_run_d_on_one_joined_long_drive_matches_its_segments(circle, tmp_path):
    """A joined ego + gt + sim-truth log gives the same result as the segment files it came from."""
    names = ("ld01_x", "ld02_y")
    joined = {}
    for kind in ("ego", "gt", "sim-truth"):
        parts = []
        for n in names:
            parts.append(tmp_path / n / f"{n}-{kind}.csv")
            parts[-1].parent.mkdir(exist_ok=True)
            parts[-1].write_bytes((circle / f"circle-{kind}.csv").read_bytes())
        joined[kind] = join(parts, tmp_path / "long_drive" / f"long_drive-{kind}.csv")
    refs = tuple(map(list, zip(_upload(joined["gt"]), _upload(joined["sim-truth"]))))
    out = run_d(uploads.split_segments(_upload(joined["ego"])), {}, 10.0, 500, 0, refs=refs)
    seg_refs = tuple(map(list, zip(*[_upload(tmp_path / n / f"{n}-{k}.csv") for n in names for k in ("gt", "sim-truth")])))
    apart = run_d([_upload(tmp_path / n / f"{n}-ego.csv") for n in names], {}, 10.0, 500, 0, refs=seg_refs)
    assert out.error == "" and out.rows == apart.rows
    assert {r["Parameter"]: r for r in out.rows}["K_lat (m/s² per u)"]["Tier"] == "Reference"


def test_run_d_ignores_a_negative_iso_prior(tmp_path):
    from tests.test_online_eps import _drive
    seg = _drive("lane", 200.0, 3)
    ego = tmp_path / "lane-ego.csv"
    with ego.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "Vehicle speed", "Yaw rate, raw", "Steering wheel speed", "Steering motor torque",
                    "Steering torque", "Steering wheel angle", "Lateral acceleration, raw"])
        for k in range(len(seg.t)):
            w.writerow([seg.t[k], seg.v[k] * 3.6, np.degrees(seg.r[k]), np.degrees(seg.delta_sw_dot[k]),
                        seg.T_EPS[k], seg.T_sens[k], 0.0, 0.0])
    iso = tmp_path / "iso-ego.csv"
    rows = ego.read_text().splitlines()
    head, body = rows[0], [r.split(",") for r in rows[1:]]
    iso.write_text("\n".join([head] + [",".join(r[:4] + [str(-float(r[4]))] + r[5:]) for r in body]) + "\n")
    out = run_d([_upload(ego)], {"sweep": _upload(iso)}, 10.0, 4000, 30)
    assert out.error == ""
    assert "no prior and no band" in out.notice
    k = float(out.rows[0]["Estimate"].split(" ")[0])
    assert k > 0  # not locked to the negative prior's band


def test_run_d_errors(circle):
    assert "no drive segment" in run_d([None], {}).error
    assert "t_max" in run_d([_upload(circle / "circle-ego.csv")], {}, 0).error


# ---------- run_online ----------

NOMINAL = {"Cf0": 80000.0, "Cr0": 90000.0, "Iz": 2800.0}  # same values as the circle sim's reference file


def _run_online(circle, **kw):
    args = dict(ego=_upload(circle / "circle-ego.csv"), gt=_upload(circle / "circle-gt.csv"),
                truth=_upload(circle / "circle-sim-truth.csv"), reference=_upload(circle / "vehicle-reference.csv"),
                measured=_upload(circle / "vehicle-measured.csv"), nominal=None, nominal_from_a=NOMINAL,
                thresholds=online.Thresholds(), backend="legacy")
    return online.run_online(**(args | kw))


def test_run_online_on_simulator_circle(circle):
    out = _run_online(circle)
    assert out.error == ""
    assert [len(out.tabs[t].figures) for t in "bce"] == [4, 4, 4]
    b = {r["Parameter"]: r for r in out.tabs["b"].rows}
    assert b["β RMSE (°)"]["Tier"] == "Reference" and b["β RMSE (°)"]["Status"] == "Pass"
    assert b["φ_b"]["Estimate"] == "Not estimated"  # Member B has no bank estimate yet
    # Raw logs carry no FR-C4 a_y correction: the gate stays closed, start values are still scored.
    c = out.tabs["c"]
    assert "No RLS update" in c.notice and all(r["Status"] in ("Pass", "Fail") for r in c.rows)
    # The simulator writes NaN torques: hands-on unknown, never off.
    assert "No T_driver" in out.tabs["e"].notice


def test_run_online_needs_start_values(circle):
    assert "start values" in _run_online(circle, nominal_from_a=None).error


def test_run_online_override_wins(circle, tmp_path):
    override = tmp_path / "nominal.csv"
    override.write_text("parameter,value\nCf0,80000\nCr0,90000\nIz,2800\n")
    out = _run_online(circle, nominal=_upload(override), nominal_from_a=None)
    assert out.error == "" and "override" in out.tabs["c"].notice
    assert "override (nominal.csv)" in start_line(NOMINAL, "nominal.csv")


def test_run_online_rejects_non_simulator_ego(circle):
    err = _run_online(circle, ego=_upload(circle / "circle-gt.csv")).error
    assert "raw simulator ego export" in err and "/tmp" not in err


def test_run_online_bad_hysteresis_is_an_error(circle):
    assert "threshold" in _run_online(circle, thresholds=online.Thresholds(hands_on=0.5, hysteresis=0.6)).error


# ---------- tables ----------

def test_row_rules():
    assert tables.row("x", 105, 100, 10)["Status"] == "Pass"
    assert tables.row("x", 120, 100, 10)["Status"] == "Fail"
    no_ref = tables.row("x", 1.0, None, 10)
    assert no_ref["Tier"] == "No reference" and no_ref["Status"] == "" and no_ref["Error %"] == "—"
    assert tables.row("x", 1.0, 2.0, None)["Target"] == "Not set"


def test_output_error_pct():
    gt = np.sin(np.linspace(0, 10, 1000))
    assert tables.output_error_pct(gt, gt) == pytest.approx(0.0)
    assert tables.output_error_pct(gt + 0.1, gt) == pytest.approx(10.0, rel=0.01)
    assert np.isnan(tables.output_error_pct(gt, np.ones_like(gt)))


# ---------- uploads ----------

def test_upload_never_writes_outside_folder(tmp_path):
    path = uploads.to_path(("data:text/csv;base64," + base64.b64encode(b"a\n").decode(), "../../evil.csv"), tmp_path)
    assert path == tmp_path / "evil.csv" and path.read_bytes() == b"a\n"


def test_read_parameters(tmp_path):
    p = tmp_path / "ref.csv"
    p.write_text("parameter,value,source\nCf0,80000,sim\n")
    assert uploads.read_parameters(p) == {"Cf0": 80000.0}
    assert uploads.read_parameters(None) == {}


# ---------- the real app ----------

def test_optional_state_replay_is_local_to_state_panel(tmp_path):
    default_app = create_app()
    default_client = default_app.server.test_client()
    assert "/state-replay" not in {rule.rule for rule in default_app.server.url_map.iter_rules()}
    assert b"b-state-replay" not in default_client.get("/_dash-layout").data

    replay = tmp_path / "replay.html"
    replay.write_text("<!doctype html><title>Verified replay</title>", encoding="utf-8")
    app = create_app(replay)
    client = app.server.test_client()
    served = client.get("/state-replay")
    assert served.mimetype == "text/html" and served.data == replay.read_bytes()
    assert b"b-state-replay" in client.get("/_dash-layout").data

    output = next(key for key in app.callback_map if "b-state-replay-frame.children" in key)
    for clicks in (1, 2):
        response = client.post("/_dash-update-component", json={
            "output": output,
            "outputs": [
                {"id": "b-state-replay-frame", "property": "children"},
                {"id": "b-state-replay", "property": "children"},
                {"id": "b-state-replay", "property": "aria-expanded"},
            ],
            "inputs": [{"id": "b-state-replay", "property": "n_clicks", "value": clicks}],
            "state": [],
            "changedPropIds": ["b-state-replay.n_clicks"],
        })
        assert response.status_code == 200
        frame = response.get_json()["response"]["b-state-replay-frame"]["children"]
        if clicks == 1:
            assert frame["props"]["src"] == "/state-replay"
            assert frame["props"]["sandbox"] == "allow-scripts"
        else:
            assert frame is None


def test_run_all_simulates_every_scenario(tmp_path):
    configs = simulator_run.scenario_configs()
    summary = simulator_run.run_all(tmp_path)
    assert summary.failed == {}
    drives = ["long_drive", "long_drive_kstep"]
    assert sorted(summary.done) == sorted([c.stem for c in configs] + drives)  # a long drive is one scenario
    assert (tmp_path / "circle" / "circle-ego.csv").is_file()
    assert (tmp_path / "straight" / "road-tilt-observations.csv").is_file()
    for drive in drives:  # one folder per long drive, no segment folders
        assert {p.name for p in (tmp_path / drive).iterdir()} == {
            f"{drive}-ego.csv", f"{drive}-gt.csv", f"{drive}-sim-truth.csv",
            "vehicle-measured.csv", "vehicle-reference.csv"}
    assert not list(tmp_path.glob("ld*"))
    assert simulator_run.summary_lines(summary)[0].startswith(f"Simulated {len(configs) + 2}/{len(configs) + 2} ")


def test_run_all_keeps_going_after_a_bad_config(tmp_path):
    configs = tmp_path / "configs"
    configs.mkdir()
    (configs / "broken.yaml").write_text("name: broken\n")
    summary = simulator_run.run_all(tmp_path / "out", configs)
    assert summary.done == {}
    assert "broken" in summary.failed
    assert simulator_run.summary_lines(summary)[1].startswith("broken: ")


def test_page_and_run_callback_over_http(circle):
    app = create_app()
    client = app.server.test_client()
    assert client.get("/").status_code == 200
    assert client.get("/_dash-layout").status_code == 200

    keys = [layout.upload_id("a", seg, "ego") for seg in layout.SEGMENTS] + ["a-long-file"]
    keys += [layout.upload_id("a", k, "file") for k in ("measured", "nominal", "reference")]
    nominal = circle.parent / "nominal-set.csv"
    nominal.write_text("parameter,value\nCf0,80000\nCr0,90000\nIz,2800\n")
    files = {"a-seg1-ego": circle / "circle-ego.csv", "a-measured-file": circle / "vehicle-measured.csv",
             "a-nominal-file": nominal}
    values = {k: _upload(files[k]) if k in files else (None, None) for k in keys}
    state = [
        {"id": s.component_id, "property": s.component_property,
         "value": values[s.component_id["index"]][0 if s.component_property == "contents" else 1]}
        for s in _states(keys)
    ]
    state += [{"id": "a-drive", "property": "value", "value": "normal"}]
    state += [{"id": i, "property": "value", "value": v} for i, _, v in layout.A_NUMBERS]
    output = next(k for k in app.callback_map if "a-plot-0.figure" in k)
    body = {
        "output": output,
        "outputs": [{"id": o.split(".")[0], "property": o.split(".")[1]} for o in output.strip(".").split("...")],
        "inputs": [{"id": "a-run", "property": "n_clicks", "value": 1}],
        "state": state,
        "changedPropIds": ["a-run.n_clicks"],
    }
    resp = client.post("/_dash-update-component", data=json.dumps(body), content_type="application/json")
    assert resp.status_code == 200
    response = resp.get_json()["response"]
    assert response["a-error"]["children"] in ("", None)
    assert "delta_off" in json.dumps(response["a-table"]["children"])
    assert response["a-nominal"]["data"]["Cf0"] > 0


def test_run_online_over_http(circle):
    app = create_app()
    client = app.server.test_client()
    keys = [layout.upload_id("o", k, "file") for k, _, _ in layout.O_FILES] + ["o-nominal-file"]
    files = {"o-ego-file": circle / "circle-ego.csv", "o-measured-file": circle / "vehicle-measured.csv"}
    values = {k: _upload(files[k]) if k in files else (None, None) for k in keys}
    state = [
        {"id": s.component_id, "property": s.component_property,
         "value": values[s.component_id["index"]][0 if s.component_property == "contents" else 1]}
        for s in _states(keys)
    ]
    state += [{"id": "a-nominal", "property": "data", "value": NOMINAL}]
    state += [{'id':'o-backend','property':'value','value':'legacy'},
              {'id':'o-imu-rate','property':'value','value':100}]
    state += [{"id": tid, "property": "value", "value": v} for tid, _, v in layout.O_THRESHOLDS]
    output = next(k for k in app.callback_map if "b-plot-0.figure" in k)
    body = {
        "output": output,
        "outputs": [{"id": o.split(".")[0], "property": o.split(".")[1]} for o in output.strip(".").split("...")],
        "inputs": [{"id": "o-run", "property": "n_clicks", "value": 1}],
        "state": state,
        "changedPropIds": ["o-run.n_clicks"],
    }
    resp = client.post("/_dash-update-component", data=json.dumps(body), content_type="application/json")
    assert resp.status_code == 200
    response = resp.get_json()["response"]
    assert response["b-error"]["children"] in ("", None)
    assert "β RMSE" in json.dumps(response["b-table"]["children"], ensure_ascii=False)
    assert "No T_driver" in response["e-notice"]["children"]
