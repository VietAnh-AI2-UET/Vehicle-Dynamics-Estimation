""""Load test files" fills tabs (a), (d) and Sidebar O with their fixed simulator files."""
import base64
import json

import pytest

from script.app import presets
from script.app.__main__ import create_app


def test_files_name_every_upload_box_of_the_tab():
    a = presets.files("a")
    assert a["a-seg1-ego"].name == "straight-ego.csv" and a["a-nominal-file"].name == "vehicle-nominal.csv"
    assert a["a-measured-file"].name == "vehicle-measured.csv" and len(a) == 9
    d = presets.files("d")
    assert d["d-ramp-ego"].name == "slow_ramp-ego.csv" and "d-measured-file" not in d and len(d) == 5
    assert d["d-long-file"].name == "long_drive-ego.csv" and "d-seg1-ego" not in d
    assert [p.name for p in d["d-refs-file"]] == ["long_drive-gt.csv", "long_drive-sim-truth.csv"]
    assert presets.files("d", drive="long_kstep")["d-long-file"].name == "long_drive_kstep-ego.csv"
    o = presets.files("o")
    assert len(o) == 8 and o["o-ego-file"].name == "driver_override-ego.csv"
    assert o["o-ego-file"].parent.name == "driver_override"
    assert o["o-tilt-file"].name == "road-tilt-observations.csv" and o["o-nominal-file"].name == "vehicle-nominal.csv"


def test_load_reports_missing_files(tmp_path):
    found, missing = presets.load("d", tmp_path)
    assert found == {} and len(missing) == 4 + 2  # long drive + 3 ISO logs, then (gt, truth)


def test_long_drive_lists_every_segment_in_drive_order():
    names = presets.long_drive(False)
    assert len(names) == 35 and names[0] == "ld01_straight_60" and names == sorted(names)
    kstep = presets.long_drive(True)
    assert len(kstep) == 35 and kstep[23].startswith("ld24_") and kstep[24].startswith("ldk25_")


def test_long_drive_loads_one_joined_log():
    a = presets.files("a", drive="long")
    assert a["a-long-file"].name == "long_drive-ego.csv" and a["a-long-file"].parent.name == "long_drive"
    assert "a-seg1-ego" not in a and a["a-measured-file"].name == "vehicle-measured.csv"
    assert presets.files("a", drive="long_kstep")["a-long-file"].name == "long_drive_kstep-ego.csv"


def _n_files(found):
    return sum(len(v[1]) if isinstance(v[1], list) else 1 for v in found.values())


@pytest.mark.parametrize("tab, drive", (("a", "normal"), ("a", "long"), ("d", "long"), ("o", None)))
def test_button_fills_every_box_over_http(tab, drive):
    found, missing = presets.load(tab, drive=drive)
    if missing:
        pytest.skip("data/sim not generated")
    app = create_app()
    client = app.server.test_client()
    key = next(k for k in app.callback_map if f"{tab}-autoload-status.children" in k)
    outputs = [o.rsplit(".", 1) for o in key.strip(".").split("...")]
    state = [dict(id=f"{tab}-drive", property="value", value=drive)] if drive is not None else []
    response = client.post("/_dash-update-component", json=dict(output=key,
        outputs=[dict(id=json.loads(i) if i.startswith("{") else i, property=prop) for i, prop in outputs],
        inputs=[dict(id=f"{tab}-autoload", property="n_clicks", value=1)], state=state,
        changedPropIds=[f"{tab}-autoload.n_clicks"]))
    assert response.status_code == 200
    result = response.get_json()["response"]
    assert f"Loaded {_n_files(found)} files" in result[f"{tab}-autoload-status"]["children"]
    boxes = [k for k in result if k.startswith("{")]
    assert len(boxes) == len(found)
    for box in boxes:
        contents, name = result[box]["contents"], result[box]["filename"]
        if isinstance(name, list):  # multi-file box (references)
            contents, name = contents[0], name[0]
        assert contents.startswith("data:text/csv;base64,") and name.endswith(".csv")
        assert base64.b64decode(contents.split(",", 1)[1]).startswith(b"t") or name.startswith(("vehicle-", "road-tilt-"))


def test_sidebars_have_load_and_run_online_buttons():
    from script.app import layout
    page = str(layout.build_layout())
    assert "a-autoload" in page and "d-autoload" in page and "o-autoload" in page
    assert "Run online" in page and "Chạy ước lượng từ tệp" not in page


@pytest.mark.parametrize("drive, expected_ktbar", (("normal", 0.0), ("long", 115.0), ("long_kstep", 115.0)))
def test_a_drive_sets_default_ktbar(drive, expected_ktbar):
    app = create_app()
    client = app.server.test_client()
    key = next(k for k in app.callback_map if "a-ktbar.value" in k)
    outputs = [o.rsplit(".", 1) for o in key.strip(".").split("...")]
    response = client.post("/_dash-update-component", json=dict(
        output=key,
        outputs=[dict(id=i, property=prop) for i, prop in outputs],
        inputs=[dict(id="a-drive", property="value", value=drive)],
        changedPropIds=["a-drive.value"],
    ))
    assert response.status_code == 200
    assert response.get_json()["response"]["a-ktbar"]["value"] == expected_ktbar


def test_slot_labels_name_the_file_the_button_loads():
    from script.app import layout
    files = presets.files("a")
    for seg, label in zip(layout.SEGMENTS, layout.SEGMENT_FILES):
        assert label.split(" ")[1] == files[f"a-{seg}-ego"].name
    d = presets.files("d")
    for key, title in layout.D_ISO_LOGS:
        assert title.startswith(d[f"d-{key}-ego"].name)
