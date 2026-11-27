"""Exercise the clean-checkout recipe and all three mounted Dash apps."""
from base64 import b64encode

from benchmarks.prepare_member_b_demos import prepare
from script.app.__main__ import member_b_demo_server


def test_generated_bundle_opens_each_tab(tmp_path):
    prepare(tmp_path)
    client = member_b_demo_server(tmp_path).test_client()
    assert client.get("/").location == "/b/"
    for tab, case in (("b", "step_steer"), ("c", "cf-drop-1676106"), ("e", "lane_keep")):
        response = client.get(f"/{tab}/_dash-layout")
        assert response.status_code == 200
        layout = response.get_json()
        tabs = next(node for node in layout["props"]["children"] if node["props"].get("id") == "tabs")
        assert tabs["props"]["value"] == tab
        for kind in ("ego", "gt"):
            path = tmp_path / case / f"{case}-{kind}.csv"
            assert b64encode(path.read_bytes()) in response.data
