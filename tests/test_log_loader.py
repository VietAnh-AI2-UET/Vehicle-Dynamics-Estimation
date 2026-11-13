"""Checks for the M12 log loader: hand-made raw logs, plus one real simulator run."""

import csv
from pathlib import Path

import numpy as np
import pytest

from script.log_loader import __main__ as cli
from script.log_loader.reader import read_csv
from script.log_loader.resample import MAX_GAP_S, make_grid, to_grid
from script.log_loader.run import load, log_name
from script.sim.run import run as run_sim

ROOT = Path(__file__).resolve().parents[1]


def _write(path: Path, columns: dict[str, list]) -> Path:
    """Writes raw columns; None becomes an empty cell."""
    names = list(columns)
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(names)
        for row in zip(*columns.values()):
            w.writerow(["" if x is None else x for x in row])
    return path


def _ego(tmp_path: Path, t0: float = 0.0, n: int = 101) -> Path:
    """1 s of ego at 100 Hz; Vehicle speed and Standstill only every 2nd row (50 Hz)."""
    t = [round(t0 + k * 0.01, 2) for k in range(n)]
    every2 = lambda vals: [v if k % 2 == 0 else None for k, v in enumerate(vals)]  # noqa: E731
    return _write(tmp_path / "test-ego.csv", {
        "t": t,
        "Vehicle speed": every2([36.0] * n),                  # km/h → 10 m/s
        "Standstill": every2([0 if k < 50 else 1 for k in range(n)]),
        "Yaw rate, raw": [5.0] * n,                           # deg/s
        "Lateral acceleration, raw": [1.0] * n,
        "Longitudinal acceleration, raw": [0.5] * n,
        "Steering wheel angle": [10.0] * n,                   # deg
        "Road slope": [10.0] * n,                             # %
        "T_req": [0.2] * n,                                   # optional, kept
        "Target speed": [1.0] * n,                            # out of scope, dropped
        "Unknown thing": [1.0] * n,                           # unknown, dropped
    })


def _gt(tmp_path: Path, t0: float = 0.5, n: int = 101) -> Path:
    t = [round(t0 + k * 0.01, 2) for k in range(n)]
    return _write(tmp_path / "test-gt.csv", {
        "t": t,
        "Ego forward velocity": [10.0] * n,
        "Ego lateral velocity": [0.5] * n,
        "Ego yaw rate": [4.0] * n,                            # deg/s
        "Ego lateral acceleration": [0.9] * n,
        "Ego forward acceleration": [0.4] * n,
        "Ego roll": [1.0] * n,
        "Ego pitch": [0.0] * n,
    })


def test_ego_is_renamed_converted_and_on_grid(tmp_path):
    ego = load(_ego(tmp_path)).ego
    assert ego["t"] == pytest.approx(make_grid(0.0, 1.0))
    assert ego["v"] == pytest.approx(10.0)
    assert ego["r"] == pytest.approx(np.radians(5.0))
    assert ego["delta_sw"] == pytest.approx(np.radians(10.0))
    assert ego["theta_ecu"] == pytest.approx(np.arctan(0.1))
    assert ego["T_req"] == pytest.approx(0.2)
    assert "Target speed" not in ego and "Unknown thing" not in ego


def test_flags_hold_instead_of_interpolating(tmp_path):
    standstill = load(_ego(tmp_path)).ego["standstill"]
    assert set(np.unique(standstill)) == {0.0, 1.0}  # never 0.5


def test_ego_and_gt_join_on_overlap(tmp_path):
    log = load(_ego(tmp_path), _gt(tmp_path))
    assert log.ego["t"][0] == pytest.approx(0.5) and log.ego["t"][-1] == pytest.approx(1.0)
    assert np.array_equal(log.ego["t"], log.gt["t"])
    assert "gt_vy" not in log.ego  # estimators never see gt (AC-16)


def test_refs_and_tiers_from_gt(tmp_path):
    log = load(_ego(tmp_path), _gt(tmp_path))
    assert log.refs["beta_ref"] == pytest.approx(np.arctan(0.05))
    assert log.refs["b_r_ref"] == pytest.approx(np.radians(1.0))
    assert log.refs["b_ay_ref"] == pytest.approx(0.1)
    assert log.tiers["vy_ref"] == "Reference"
    assert log.tiers["bank_ref"] == "Approximate reference"


def test_beta_ref_is_nan_at_low_speed():
    from script.log_loader.refs import from_gt

    gt = {"t": np.zeros(2), "gt_vx": np.array([0.5, 10.0]), "gt_vy": np.array([0.1, 0.1])}
    beta = from_gt({}, gt)["beta_ref"]
    assert np.isnan(beta[0]) and beta[1] == pytest.approx(np.arctan(0.01))


def test_truth_overrides_gt_and_warns_on_unknown(tmp_path):
    truth = _write(tmp_path / "truth.csv", {
        "t": [k * 0.01 for k in range(201)],
        "bank_ref": [0.02] * 201,
        "nonsense_ref": [1.0] * 201,
    })
    with pytest.warns(UserWarning, match="nonsense_ref"):
        log = load(_ego(tmp_path), _gt(tmp_path), truth)
    assert log.refs["bank_ref"] == pytest.approx(0.02)
    assert log.tiers["bank_ref"] == "Reference"
    assert "nonsense_ref" not in log.refs


def test_no_gt_no_refs(tmp_path):
    log = load(_ego(tmp_path))
    assert log.gt is None and list(log.refs) == ["t"] and log.tiers == {}


def test_long_gap_stays_nan():
    t = np.array([0.0, 0.01, 0.02, 0.5, 0.51])
    grid = make_grid(0.0, 0.51)
    out = to_grid({"t": t, "a_y": np.arange(5.0)}, grid)["a_y"]
    inside = (grid > 0.02 + 1e-9) & (grid < 0.5 - 1e-9)
    assert 0.5 - 0.02 > MAX_GAP_S
    assert np.isnan(out[inside]).all() and not np.isnan(out[~inside]).any()


def test_short_gap_is_interpolated():
    out = to_grid({"t": np.array([0.0, 0.04]), "a_y": np.array([0.0, 4.0])}, make_grid(0.0, 0.04))["a_y"]
    assert out == pytest.approx([0.0, 1.0, 2.0, 3.0, 4.0])


def test_yaw_is_unwrapped():
    t = np.array([0.0, 0.02])
    out = to_grid({"t": t, "gt_yaw": np.array([np.pi - 0.1, -np.pi + 0.1])}, make_grid(0.0, 0.02))["gt_yaw"]
    assert out[1] == pytest.approx(np.pi)  # halfway across the wrap, not through 0


def test_missing_required_column_names_feature(tmp_path):
    with pytest.raises(ValueError, match=r"\(d\) needs .*T_EPS"):
        load(_ego(tmp_path), features=["d"])
    load(_ego(tmp_path), features=["a"])  # (a) has everything


def test_non_numeric_cell_names_column(tmp_path):
    p = _write(tmp_path / "bad.csv", {"t": [0, 0.01], "Vehicle speed": ["fast", 1]})
    with pytest.raises(ValueError, match="Vehicle speed"):
        read_csv(p)


def test_log_name():
    assert log_name(Path("x/circle-ego.csv")) == "circle"
    assert log_name(Path("run1.csv")) == "run1"


def test_cli_writes_all_files(tmp_path):
    out = tmp_path / "out"
    code = cli.main(["--ego", str(_ego(tmp_path)), "--gt", str(_gt(tmp_path)), "--out", str(out)])
    assert code == 0
    assert sorted(p.name for p in out.iterdir()) == [
        "test-ego.csv", "test-gt.csv", "test-ref-tiers.csv", "test-refs.csv",
    ]
    assert read_csv(out / "test-ego.csv")["v"] == pytest.approx(10.0)


def test_cli_error_exit_code(tmp_path):
    assert cli.main(["--ego", str(_ego(tmp_path)), "--for", "d", "--out", str(tmp_path)]) == 1


def test_loads_real_simulator_output(tmp_path):
    run_sim(ROOT / "script" / "sim" / "configs" / "circle.yaml", tmp_path)
    d = tmp_path / "circle"
    log = load(d / "circle-ego.csv", d / "circle-gt.csv", d / "circle-sim-truth.csv", features=["a", "b"])
    raw = read_csv(d / "circle-ego.csv")
    assert len(log.ego["t"]) == len(raw["t"])
    assert log.ego["v"] == pytest.approx(raw["Vehicle speed"] / 3.6)
    assert log.tiers["beta_ref"] == "Reference" and log.tiers["bank_ref"] == "Reference"  # truth wins
    assert not np.isnan(log.refs["vy_ref"]).any()
