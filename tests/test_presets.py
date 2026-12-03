""""Load test files" fills tabs (a) and (d) with their fixed simulator files."""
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
    assert d["d-ramp-ego"].name == "slow_ramp-ego.csv" and "d-measured-file" not in d and len(d) == 10
    assert [p.name for p in d["d-refs-file"]][:2] == ["straight-gt.csv", "straight-sim-truth.csv"]


def test_load_reports_missing_files(tmp_path):
    found, missing = presets.load("d", tmp_path)
    assert found == {} and len(missing) == 9 + 8  # 9 single boxes + 4 scenarios × (gt, truth)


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


@pytest.mark.parametrize("tab, drive", (("a", "normal"), ("a", "long"), ("d", "normal")))
def test_button_fills_every_box_over_http(tab, drive):
    found, missing = presets.load(tab, drive=drive)
    if missing:
        pytest.skip("data/sim not generated")
    app = create_app()
    client = app.server.test_client()
    key = next(k for k in app.callback_map if f"{tab}-autoload-status.children" in k)
    outputs = [o.rsplit(".", 1) for o in key.strip(".").split("...")]
    state = [dict(id="a-drive", property="value", value=drive)] if tab == "a" else []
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
        assert base64.b64decode(contents.split(",", 1)[1]).startswith(b"t") or name.startswith("vehicle-")


def test_online_sidebar_has_no_load_button():
    from script.app import layout
    page = str(layout.build_layout())
    assert "a-autoload" in page and "d-autoload" in page and "o-autoload" not in page


def test_slot_labels_name_the_file_the_button_loads():
    from script.app import layout
    for tab in ("a", "d"):
        files = presets.files(tab)
        for seg, label in zip(layout.SEGMENTS, layout.SEGMENT_FILES):
            assert label.split(" ")[1] == files[f"{tab}-{seg}-ego"].name
    d = presets.files("d")
    for key, title in layout.D_ISO_LOGS:
        assert title.startswith(d[f"d-{key}-ego"].name)
