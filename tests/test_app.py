"""Checks for the M11 Dash app: Run logic on real files, table rules, and one real HTTP callback."""

import base64
import csv
import json
from pathlib import Path

import numpy as np
import pytest

import tests.test_eps as eps_plant
from script.app import layout, tables, uploads
from script.app.__main__ import create_app
from script.app.callbacks import _states, run_a, run_d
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


def _raw_eps(folder: Path, log, with_gt: bool = True) -> tuple:
    """Writes one synthetic EPS log in raw vehicle format (real names, deg, km/h), plus gt."""
    ego = folder / f"{log.name}-ego.csv"
    with ego.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "Steering wheel angle", "Steering wheel speed", "Steering torque",
                    "Steering motor torque", "Vehicle speed"])
        for k in range(len(log.t)):
            w.writerow([log.t[k], np.degrees(log.delta_sw[k]), np.degrees(log.delta_sw_dot[k]),
                        log.T_sens[k], log.T_EPS[k], log.v[k] * 3.6])
    if not with_gt:
        return _upload(ego), None
    gt = folder / f"{log.name}-gt.csv"
    with gt.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "Steering robot angle"])
        w.writerows(zip(log.t, np.degrees(log.delta_sw)))
    return _upload(ego), _upload(gt)


# ---------- run_a ----------

def test_run_a_on_simulator_circle(circle):
    out = run_a(
        {"circle": (_upload(circle / "circle-ego.csv"), _upload(circle / "circle-gt.csv"))},
        _upload(circle / "vehicle-measured.csv"),
        _upload(circle / "vehicle-reference.csv"),
    )
    assert out.error == ""
    rows = {r["Parameter"]: r for r in out.rows}
    assert rows["m"]["Tier"] == "Measured"
    assert rows["K_us"]["Tier"] == "Reference" and rows["K_us"]["Status"] in ("Pass", "Fail")
    assert rows["Cf0"]["Estimate"] == "—"  # circle alone cannot give Cf0
    assert len(out.figures) == 2


def test_run_a_needs_measured(circle):
    out = run_a({"circle": (_upload(circle / "circle-ego.csv"), None)}, None, None)
    assert "measured" in out.error and out.figures == []


def test_run_a_missing_column_is_named(tmp_path, circle):
    bad = tmp_path / "bad-ego.csv"
    bad.write_text("t,Vehicle speed\n0,36\n0.01,36\n")
    out = run_a({"circle": (_upload(bad), None)}, _upload(circle / "vehicle-measured.csv"), None)
    assert "delta_sw" in out.error


# ---------- run_d ----------

def test_run_d_on_raw_eps_logs(tmp_path):
    pairs = {"step": _raw_eps(tmp_path, eps_plant._step()), "sweep": _raw_eps(tmp_path, eps_plant._sweep()),
             "ramp": _raw_eps(tmp_path, eps_plant._ramp())}
    ref = tmp_path / "ref.csv"
    ref.write_text(f"parameter,value,source\nT_fric,{eps_plant.T_FRIC},sim\ntau_d,{eps_plant.TAU_D},sim\n")
    out = run_d(pairs, _upload(ref))
    assert out.error == ""
    assert "No T_req" in out.notice  # FR-U12
    rows = {r["Parameter"]: r for r in out.rows}
    assert rows["T_fric"]["Status"] == "Pass" and rows["tau_d"]["Status"] == "Pass"
    assert rows["J_c"]["Tier"] == "No reference" and rows["J_c"]["Status"] == ""
    angle = [r for r in out.rows if r["Parameter"].startswith("delta_sw predicted")][0]
    assert angle["Status"] == "Pass"  # AC-08: sweep reproduced within 5 % of amplitude


def test_run_d_without_logs_is_an_error():
    assert "no EPS log" in run_d({"step": (None, None)}, None).error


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

def test_page_and_run_callback_over_http(circle):
    app = create_app()
    client = app.server.test_client()
    assert client.get("/").status_code == 200
    assert client.get("/_dash-layout").status_code == 200

    keys = [layout.upload_id("a", k, kind) for k, _ in layout.A_LOGS for kind in ("ego", "gt")]
    keys += [layout.upload_id("a", "measured", "file"), layout.upload_id("a", "reference", "file")]
    files = {"a-circle-ego": circle / "circle-ego.csv", "a-measured-file": circle / "vehicle-measured.csv"}
    values = {k: _upload(files[k]) if k in files else (None, None) for k in keys}
    state = [
        {"id": s.component_id, "property": s.component_property,
         "value": values[s.component_id["index"]][0 if s.component_property == "contents" else 1]}
        for s in _states(keys)
    ]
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
    assert "K_us" in json.dumps(response["a-table"]["children"])
