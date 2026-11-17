"""Simulator (M10) checks: file format, reproducibility, physics sanity, input errors."""

import csv
import math
import shutil
from pathlib import Path

import numpy as np
import pytest

from script.estimators.EPS.inputs import from_table as eps_log
from script.estimators.EPS.run import identify as identify_eps
from script.estimators.nominal.inputs import from_table, load_measured
from script.estimators.nominal.transient import fit_transient
from script.log_loader.run import load as load_log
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
    for name in SCENARIOS:
        run(CONFIGS / f"{name}.yaml", out)
    return out


SCENARIOS = ("circle", "straight", "step_steer", "sine_sweep", "slow_ramp")


@pytest.mark.parametrize("name", SCENARIOS)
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


def test_step_steer_rise_time_and_steady_state(outputs):
    """ISO 7401: 10–90 % steering rise ≤ 0.15 s; a_y settles near ay_target (4 m/s²)."""
    gt = _read(outputs / "step_steer" / "step_steer-gt.csv")
    t, swa, ay = gt["t"], gt["Steering robot angle"], gt["Ego lateral acceleration"]
    assert np.all(swa[t < 2.0] == 0)
    held = (t > 5.0) & (t < 6.0)
    amplitude = np.mean(swa[held])
    rise = t[np.argmax(swa > 0.9 * amplitude)] - t[np.argmax(swa > 0.1 * amplitude)]
    assert rise <= 0.15
    # Linear-gain amplitude; the Pacejka curve gives a little less a_y.
    assert np.mean(ay[held]) == pytest.approx(4.0, rel=0.05)
    assert abs(swa[-1]) < 0.01 * amplitude  # steered back to 0
    assert gt["Ego speed"][-1] * 3.6 == pytest.approx(80.0, abs=1.0)


def test_sine_sweep_frequency_rises(outputs):
    """Linear chirp 0.2 → 2 Hz over 2–42 s: count zero crossings in the first and last 5 s."""
    gt = _read(outputs / "sine_sweep" / "sine_sweep-gt.csv")
    t, swa = gt["t"], gt["Steering robot angle"]
    assert np.all(swa[t < 2.0] == 0)

    def mean_freq(lo, hi):
        s = swa[(t >= lo) & (t < hi)]
        return np.count_nonzero(np.diff(np.sign(s)) != 0) / 2 / (hi - lo)

    assert mean_freq(2.0, 7.0) == pytest.approx(0.2 + 1.8 * 2.5 / 40, abs=0.15)
    assert mean_freq(37.0, 42.0) == pytest.approx(0.2 + 1.8 * 37.5 / 40, abs=0.15)


def test_transient_fit_recovers_stiffness_from_iso7401_logs(outputs):
    """End to end: sim ego → log_loader → fit_transient gives Cf0, Cr0, Iz within 10 % (AC-01)."""
    logs = [from_table(load_log(outputs / n / f"{n}-ego.csv").ego, n) for n in ("step_steer", "sine_sweep")]
    result = fit_transient(logs, load_measured(outputs / "step_steer" / "vehicle-measured.csv"))
    with (outputs / "step_steer" / "vehicle-reference.csv").open() as f:
        ref = {r["parameter"]: float(r["value"]) for r in csv.DictReader(f)}
    assert result.Cf0 == pytest.approx(ref["Cf0"], rel=0.10)
    assert result.Cr0 == pytest.approx(ref["Cr0"], rel=0.10)
    assert result.Iz == pytest.approx(ref["Iz"], rel=0.10)
    assert result.offsets["b_r"] == pytest.approx(math.radians(0.3), abs=2e-4)


def test_slow_ramp_is_a_triangle(outputs):
    """0 → +90 → −90 → 0 deg at 5 deg/s from t = 2 s."""
    gt = _read(outputs / "slow_ramp" / "slow_ramp-gt.csv")
    angle = lambda t: np.interp(t, gt["t"], gt["Steering robot angle"])
    assert angle(1.0) == 0.0
    assert angle(2.0 + 18.0) == pytest.approx(90.0, abs=0.5)
    assert angle(2.0 + 54.0) == pytest.approx(-90.0, abs=0.5)
    assert angle(2.0 + 36.0) == pytest.approx(0.0, abs=0.5)
    assert np.max(np.abs(gt["Steering robot speed"])) == pytest.approx(5.0, abs=0.5)


def test_eps_torque_is_hands_off_column_torque(outputs):
    """Hands off: torsion bar torque ≈ 0; while the step is held, T_EPS ≈ k_tb · δ."""
    ego = _read(outputs / "step_steer" / "step_steer-ego.csv")
    t = ego["t"]
    held = (t > 5.0) & (t < 6.0)
    assert abs(np.mean(ego["Steering torque"])) < 0.01
    k_tb = 2.5
    expected = k_tb * np.radians(np.mean(ego["Steering wheel angle"][held]))
    assert np.mean(ego["Steering motor torque"][held]) == pytest.approx(expected, rel=0.02)


def test_eps_fit_recovers_column_from_step_sweep_ramp(outputs):
    """End to end: sim ego → log_loader → tab (d) fit gives J_c, B_c, k_tb, T_fric within 10 % (AC-08)."""
    names = {"step": "step_steer", "sweep": "sine_sweep", "ramp": "slow_ramp"}
    logs = {k: eps_log(load_log(outputs / n / f"{n}-ego.csv").ego, k) for k, n in names.items()}
    p = identify_eps(**logs).column.params
    with (outputs / "slow_ramp" / "vehicle-reference.csv").open() as f:
        ref = {r["parameter"]: float(r["value"]) for r in csv.DictReader(f)}
    for name in ("J_c", "B_c", "k_tb", "T_fric"):
        assert getattr(p, name) == pytest.approx(ref[name], rel=0.10), name
    # The 50 Hz hold on Steering motor torque pulls the fitted delay about 7 ms low.
    assert p.tau_d == pytest.approx(ref["tau_d"], abs=0.01)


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
        assert [r["parameter"] for r in csv.DictReader(f)] == [
            "Cf0", "Cr0", "Iz", "K_us", "J_c", "B_c", "k_tb", "T_fric", "tau_d"
        ]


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


@pytest.mark.parametrize(
    ("name", "old", "new", "match"),
    [
        ("step_steer", "  rate_degs: 400", "", "rate_degs"),
        ("sine_sweep", "  f_end_hz: 2.0", "", "f_end_hz"),
        ("step_steer", "v_start_kmh: 80", "v_start_kmh: 0", "v_start_kmh"),
        ("sine_sweep", "t_start: 2.0", "t_start: 50.0", "t_start"),
        ("sine_sweep", "f_end_hz: 2.0", "f_end_hz: 0.1", "f_start_hz"),
        ("slow_ramp", "  amplitude_deg: 90", "", "amplitude_deg"),
        ("slow_ramp", "rate_degs: 5 ", "rate_degs: 0 ", "rate_degs"),
    ],
)
def test_open_loop_yaml_errors(tmp_path, name, old, new, match):
    text = (CONFIGS / f"{name}.yaml").read_text()
    assert old in text
    (tmp_path / f"{name}.yaml").write_text(text.replace(old, new))
    with pytest.raises(ValueError, match=match):
        load_config(tmp_path / f"{name}.yaml")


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
