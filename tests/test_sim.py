"""Simulator (M10) checks: file format, reproducibility, physics sanity, input errors."""

import csv
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from script.sim import __main__ as cli
from script.sim.config import load_config, load_disturbance, load_vehicle
from script.sim.disturbance import conditions_at
from script.sim.run import run

ROOT = Path(__file__).resolve().parents[1]
CONFIGS = ROOT / "script" / "sim" / "configs"


def _signal_list(source: str) -> list[str]:
    with (ROOT / "data" / "motion-signal-list.csv").open(newline="") as f:
        rows = list(csv.reader(f))[2:]
    return [name for src, name, *_ in rows if src == source]


def _read(path: Path) -> dict[str, np.ndarray]:
    with path.open(newline="") as f:
        reader = csv.reader(f)
        header = next(reader)
        data = np.array([[float(x) for x in row] for row in reader])
    return {name: data[:, i] for i, name in enumerate(header)}


@pytest.fixture(scope="module")
def outputs(tmp_path_factory) -> Path:
    out = tmp_path_factory.mktemp("sim")
    for name in ("circle", "straight"):
        run(CONFIGS / f"{name}.yaml", out)
    return out


@pytest.mark.parametrize("name", ["circle", "straight"])
def test_columns_match_signal_list(outputs, name):
    """FR-S4, FR-S7: real names, in order; ego 42, gt 19 ego-related signals."""
    ego = _read(outputs / name / f"{name}-ego.csv")
    gt = _read(outputs / name / f"{name}-gt.csv")
    assert list(ego) == ["t", *_signal_list("ego")]
    assert list(gt) == ["t", *[s for s in _signal_list("gt") if s.startswith(("Ego", "Steering"))]]
    assert len(ego) - 1 == 42 and len(gt) - 1 == 19
    np.testing.assert_allclose(np.diff(ego["t"]), 0.01, atol=1e-9)


def test_same_seed_gives_identical_files(outputs, tmp_path):
    """FR-S5."""
    run(CONFIGS / "circle.yaml", tmp_path)
    for path in (outputs / "circle").iterdir():
        assert path.read_bytes() == (tmp_path / "circle" / path.name).read_bytes(), path.name


def test_circle_holds_radius_and_speed(outputs):
    gt = _read(outputs / "circle" / "circle-gt.csv")
    radius = np.hypot(gt["Ego X position"], gt["Ego Y position"] - 100.0)
    assert np.max(np.abs(radius - 100.0)) < 0.5
    v_end = gt["Ego speed"][-1] * 3.6
    assert v_end == pytest.approx(80.0, abs=2.0)
    # Steady state: r = v / R
    k = len(gt["t"]) // 2
    assert math.radians(gt["Ego yaw rate"][k]) == pytest.approx(gt["Ego speed"][k] / 100.0, rel=0.01)


def test_circle_low_g_understeer_matches_reference(outputs):
    """In the linear tyre range, δ vs a_y slope from the noise-free gt equals the reference K_us."""
    gt = _read(outputs / "circle" / "circle-gt.csv")
    delta = np.radians(gt["Steering robot angle"]) / 15.0
    ay = gt["Ego lateral acceleration"]
    mask = (gt["t"] > 3) & (ay > 0.3) & (ay < 2.0)
    slope = np.polyfit(ay[mask], delta[mask], 1)[0]
    reference = {row["parameter"]: float(row["value"]) for row in csv.DictReader((outputs / "circle" / "vehicle-reference.csv").open())}
    assert slope == pytest.approx(reference["K_us"], rel=0.03)


def test_ego_has_bias_and_gravity_leak(outputs):
    """Straight: bank 2°, grade 3 % from t = 30 s; biases from t = 0."""
    ego = _read(outputs / "straight" / "straight-ego.csv")
    gt = _read(outputs / "straight" / "straight-gt.csv")
    truth = _read(outputs / "straight" / "straight-sim-truth.csv")
    still = ego["t"] < 4.5
    assert np.mean(np.radians(ego["Yaw rate, raw"][still])) == pytest.approx(math.radians(0.3), abs=2e-4)
    assert np.mean(ego["Lateral acceleration, raw"][still]) == pytest.approx(0.05, abs=0.01)
    assert np.all(ego["Standstill"][still] == 1)

    late = ego["t"] > 40
    leak_ay = ego["Lateral acceleration, raw"][late] - gt["Ego lateral acceleration"][late]
    assert np.mean(leak_ay) == pytest.approx(9.81 * math.sin(math.radians(2.0)) + 0.05, abs=0.01)
    leak_ax = ego["Longitudinal acceleration, raw"][late] - gt["Ego forward acceleration"][late]
    assert np.mean(leak_ax) == pytest.approx(9.81 * math.sin(math.atan(0.03)) + 0.02, abs=0.01)
    assert truth["bank_ref"][-1] == pytest.approx(math.radians(2.0))
    assert truth["grade_ref"][0] == 0.0


def test_slow_signals_are_held(outputs):
    ego = _read(outputs / "circle" / "circle-ego.csv")
    speed = ego["Vehicle speed"]
    assert np.all(speed[1::2] == speed[0::2][: len(speed[1::2])])  # 50 Hz on the 100 Hz grid
    brake = ego["Friction brake torque, all wheels"]
    assert np.all(brake == 0)


def test_measured_and_reference_split(outputs):
    with (outputs / "circle" / "vehicle-measured.csv").open() as f:
        assert [r["parameter"] for r in csv.DictReader(f)] == ["m", "lf", "lr", "steering_ratio"]
    with (outputs / "circle" / "vehicle-reference.csv").open() as f:
        assert [r["parameter"] for r in csv.DictReader(f)] == ["Cf0", "Cr0", "Iz", "K_us"]


def test_conditions_hold_between_change_points():
    points = load_disturbance(CONFIGS / "straight-disturbance.csv")
    assert conditions_at(points, 29.99).bank == 0.0
    assert conditions_at(points, 30.0).bank == pytest.approx(math.radians(2.0))
    assert conditions_at(points, 1e6).grade == pytest.approx(math.atan(0.03))


def test_missing_vehicle_parameter_names_it(tmp_path):
    src = (CONFIGS / "vehicle-true.csv").read_text().splitlines()
    (tmp_path / "vehicle-true.csv").write_text("\n".join(l for l in src if not l.startswith("Cr,")) + "\n")
    with pytest.raises(ValueError, match="Cr"):
        load_vehicle(tmp_path / "vehicle-true.csv")


def test_missing_yaml_field_names_it(tmp_path):
    text = (CONFIGS / "circle.yaml").read_text().replace("  radius_m: 100", "")
    (tmp_path / "circle.yaml").write_text(text)
    with pytest.raises(ValueError, match="radius_m"):
        load_config(tmp_path / "circle.yaml")


def test_disturbance_must_start_at_zero(tmp_path):
    path = tmp_path / "x-disturbance.csv"
    lines = (CONFIGS / "circle-disturbance.csv").read_text().splitlines()
    path.write_text(lines[0] + "\n" + lines[1].replace("0.0,", "1.0,", 1) + "\n")
    with pytest.raises(ValueError, match="t = 0"):
        load_disturbance(path)


def test_cli_error_exit_code(tmp_path, capsys):
    for name in ("circle.yaml", "vehicle-true.csv"):
        shutil.copy(CONFIGS / name, tmp_path / name)
    assert cli.main([str(tmp_path / "circle.yaml"), "--out", str(tmp_path / "out")]) == 1
    assert "circle-disturbance.csv" in capsys.readouterr().err
