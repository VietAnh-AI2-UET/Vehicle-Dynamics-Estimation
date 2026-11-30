"""End-to-end regression checks on deterministic CSVs generated from the demo configs."""
import base64
import csv
from pathlib import Path

import numpy as np
import pytest

from script.app.online import Thresholds, run_online
from script.sim.run import run


CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs"


def upload(path):
    return "data:text/csv;base64," + base64.b64encode(path.read_bytes()).decode("ascii"), path.name


@pytest.mark.parametrize("scenario, expected_updates", [
    ("cf-drop-1676106", 1), ("straight-1676505", 0), ("lane_keep", None),
])
def test_generated_member_b_demo(tmp_path, scenario, expected_updates):
    slow = expected_updates is not None
    configs = CONFIGS / "online-demo" / scenario if slow else CONFIGS
    run(configs / f"{scenario}.yaml", tmp_path, slow_inputs=slow)
    folder = tmp_path / scenario
    nominal = folder / "vehicle-nominal.csv" if slow else CONFIGS / "lane_keep-nominal.csv"
    result = run_online(
        ego=upload(folder / f"{scenario}-ego.csv"), gt=None,
        truth=upload(folder / f"{scenario}-sim-truth.csv"), reference=None,
        measured=upload(folder / "vehicle-measured.csv"), nominal=upload(nominal),
        nominal_from_a=None, thresholds=Thresholds(),
        tilt=upload(folder / "road-tilt-observations.csv") if slow else None,
        handwheel=None if slow else upload(folder / "vehicle-handwheel.csv"),
    )
    assert not result.error, result.error
    assert "M6 LOCKED, 0 updates" in result.tabs["b"].notice
    if slow:
        tab = result.tabs["c"]
        assert not tab.error, tab.error
        metrics = {row["Parameter"]: row["Estimate"] for row in tab.rows}
        # This row is only produced by the slow upload path, including on a straight.
        assert "M5 mở, tổng thời gian" in metrics
        assert "Gate open" not in metrics and "RLS updates" not in metrics
        if expected_updates:
            assert f"{expected_updates} lần cập nhật" in tab.notice, tab.notice
        else:
            assert tab.notice.startswith("Giữ tham số danh định"), tab.notice
        return

    estimate = np.asarray(result.tabs["e"].figures[0].data[0].y, dtype=float)
    with (folder / f"{scenario}-sim-truth.csv").open(encoding="utf-8", newline="") as stream:
        truth = list(csv.DictReader(stream))
    np.testing.assert_allclose(result.tabs["e"].figures[0].data[0].x,
                               [float(row["t"]) for row in truth], rtol=0, atol=1e-8)
    reference = np.array([float(row["T_driver_ref"]) for row in truth])
    paired = np.isfinite(estimate) & np.isfinite(reference)
    assert paired.mean() >= .99, f"Paired torque coverage {paired.mean():.2%}"
    rmse = np.sqrt(np.mean((estimate[paired] - reference[paired]) ** 2))
    print(f"{scenario}: torque RMSE {rmse:.4f} Nm, paired {paired.sum()}/{len(paired)}")
    assert rmse <= .12  # Local baseline is 0.0843 Nm on this fixed simulation.
