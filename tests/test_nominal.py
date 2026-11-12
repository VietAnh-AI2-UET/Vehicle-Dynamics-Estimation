"""Synthetic checks for nominal identification (a).

Truth stays in this test module. The plant integrates the linear bicycle model
with 1 ms explicit midpoint steps and samples every 10 ms, independently of
the estimator's 10 ms RK4 in ``bicycle.simulate``.
"""

import csv
from pathlib import Path

import numpy as np
import pytest

from script.estimators.nominal import __main__ as cli
from script.estimators.nominal.circle import check_steering_ratio, fit_circle, _steady_state_mask
from script.estimators.nominal.inputs import EgoLog, MeasuredParams, load_log, load_measured
from script.estimators.nominal.run import identify
from script.estimators.nominal.transient import fit_transient

M, LF, LR, I_S = 1600.0, 1.2, 1.6, 15.0
CF, CR, IZ = 80_000.0, 100_000.0, 2_500.0
K_US = M / (LF + LR) * (LR / CF - LF / CR)
B_R, B_AY = 0.004, 0.15  # sensor biases
DT = 0.01


def _measured(Iz: float | None = IZ, steering_ratio: float = I_S) -> MeasuredParams:
    return MeasuredParams(m=M, lf=LF, lr=LR, steering_ratio=steering_ratio, Iz=Iz)


def _plant(name: str, t: np.ndarray, delta_sw: np.ndarray, v: np.ndarray, seed: int) -> EgoLog:
    """Linear bicycle, 1 ms midpoint, inputs linearly interpolated; adds bias and noise."""
    fine_t = np.arange(t[0], t[-1] + 1e-9, 0.001)
    d = np.interp(fine_t, t, delta_sw) / I_S
    vv = np.interp(fine_t, t, v)

    def f(vy, r, d, v):
        Fyf = CF * (d - (vy + LF * r) / v)
        Fyr = CR * (-(vy - LR * r) / v)
        return (Fyf + Fyr) / M - v * r, (LF * Fyf - LR * Fyr) / IZ, (Fyf + Fyr) / M

    vy = r = 0.0
    r_out, ay_out = np.empty(len(fine_t)), np.empty(len(fine_t))
    for k in range(len(fine_t)):
        dvy, dr, ay = f(vy, r, d[k], vv[k])
        r_out[k], ay_out[k] = r, ay
        h = 0.001
        dvy2, dr2, _ = f(vy + 0.5 * h * dvy, r + 0.5 * h * dr, d[k], vv[k])
        vy, r = vy + h * dvy2, r + h * dr2
    rng = np.random.default_rng(seed)
    r_s = np.interp(t, fine_t, r_out) + B_R + rng.normal(0, 0.002, len(t))
    ay_s = np.interp(t, fine_t, ay_out) + B_AY + rng.normal(0, 0.05, len(t))
    return EgoLog(name=name, t=t, delta_sw=delta_sw + rng.normal(0, 0.001, len(t)), a_y=ay_s, r=r_s, v=v)


def _circle_log(seed: int = 0, radius: float = 40.0) -> EgoLog:
    """Quasi-steady constant-radius circle with slowly rising speed (steady-state formula)."""
    t = np.arange(0.0, 120.0, DT)
    v = np.interp(t, [0, 10, 110, 120], [5, 5, 18, 18])
    a_y = v**2 / radius
    delta = (LF + LR) / radius + K_US * a_y
    rng = np.random.default_rng(seed)
    return EgoLog(
        name="circle",
        t=t,
        delta_sw=I_S * delta + rng.normal(0, 0.002, len(t)),
        a_y=a_y + B_AY + rng.normal(0, 0.05, len(t)),
        r=v / radius + B_R + rng.normal(0, 0.002, len(t)),
        v=v,
    )


def _step_log() -> EgoLog:
    t = np.arange(0.0, 8.0, DT)
    return _plant("step", t, np.interp(t, [0, 2.0, 2.15, 8], [0, 0, 0.5, 0.5]), np.full_like(t, 20.0), 1)


def _sweep_log() -> EgoLog:
    t = np.arange(0.0, 20.0, DT)
    freq = 0.2 + (3.0 - 0.2) * t / t[-1]
    phase = 2 * np.pi * np.cumsum(freq) * DT
    return _plant("sweep", t, 0.3 * np.sin(phase), np.full_like(t, 20.0), 2)


@pytest.fixture(scope="module")
def transient_logs() -> list[EgoLog]:
    return [_step_log(), _sweep_log()]


def test_circle_recovers_understeer_gradient():
    result = fit_circle(_circle_log(), _measured())
    assert result.K_us == pytest.approx(K_US, rel=0.05)
    assert result.K_us_std < 0.05 * K_US
    assert result.ratio_warning is None


def test_circle_mirrors_right_hand_turn():
    log = _circle_log()
    mirrored = EgoLog(log.name, log.t, -log.delta_sw, -log.a_y, -log.r, log.v)
    assert fit_circle(mirrored, _measured()).K_us == pytest.approx(K_US, rel=0.05)


def test_steering_ratio_check_warns_only_on_mismatch():
    log = _circle_log()
    mask = _steady_state_mask(log)
    assert check_steering_ratio(log, _measured(), mask) is None
    warning = check_steering_ratio(log, _measured(steering_ratio=18.0), mask)
    assert warning is not None and "FR-A6" in warning


def test_transient_recovers_stiffness_with_measured_iz(transient_logs):
    result = fit_transient(transient_logs, _measured())
    assert result.Cf0 == pytest.approx(CF, rel=0.05)
    assert result.Cr0 == pytest.approx(CR, rel=0.05)
    assert not result.Iz_estimated and result.Iz == IZ
    assert result.offsets["b_r"] == pytest.approx(B_R, abs=0.002)
    assert result.offsets["b_ay"] == pytest.approx(B_AY, abs=0.05)


def test_transient_estimates_iz_when_not_measured(transient_logs):
    result = fit_transient(transient_logs, _measured(Iz=None))
    assert result.Iz_estimated
    assert result.Cf0 == pytest.approx(CF, rel=0.05)
    assert result.Cr0 == pytest.approx(CR, rel=0.05)
    assert result.Iz == pytest.approx(IZ, rel=0.10)
    assert set(result.std) == {"Cf0", "Cr0", "Iz"}


def test_identify_all_three(transient_logs):
    result = identify(_measured(Iz=None), circle=_circle_log(), step=transient_logs[0], sweep=transient_logs[1])
    nominal = result.nominal
    assert nominal.K_us == pytest.approx(K_US, rel=0.05)
    assert nominal.Cf0 == pytest.approx(CF, rel=0.05)
    assert not nominal.Iz_measured
    assert set(result.predictions) == {"circle", "step", "sweep"}


def test_identify_circle_only_leaves_stiffness_empty():
    result = identify(_measured(), circle=_circle_log())
    assert result.nominal.K_us is not None
    assert result.nominal.Cf0 is None and result.nominal.Cr0 is None
    assert result.predictions == {}


def test_identify_without_logs_fails():
    with pytest.raises(ValueError, match="no manoeuvre log"):
        identify(_measured())


def _write_measured(path: Path, skip: str | None = None) -> Path:
    rows = [("m", M), ("lf", LF), ("lr", LR), ("steering_ratio", I_S)]
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["parameter", "value", "source"])
        w.writerows([name, value, "simulator"] for name, value in rows if name != skip)
    return path


def _write_log(log: EgoLog, path: Path, drop: str | None = None) -> Path:
    cols = {"t": log.t, "delta_sw": log.delta_sw, "a_y": log.a_y, "r": log.r, "v": log.v, "a_x": log.v * 0}
    cols.pop(drop, None)
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        w.writerows(zip(*cols.values()))
    return path


@pytest.mark.parametrize("row", ["m", "lf", "lr", "steering_ratio"])
def test_missing_measured_row_names_it(tmp_path, row):
    """AC-15."""
    with pytest.raises(ValueError, match=row):
        load_measured(_write_measured(tmp_path / "measured.csv", skip=row))


def test_load_measured_reads_optional_iz(tmp_path):
    path = _write_measured(tmp_path / "measured.csv")
    assert load_measured(path).Iz is None
    with path.open("a", newline="") as f:
        csv.writer(f).writerow(["Iz", IZ, "workshop"])
    assert load_measured(path).Iz == IZ


def test_load_log_keeps_required_columns_and_rejects_missing(tmp_path):
    log = _circle_log()
    loaded = load_log(_write_log(log, tmp_path / "ok.csv"), "circle")
    np.testing.assert_allclose(loaded.r, log.r)
    assert load_log(None, "step") is None
    with pytest.raises(ValueError, match="delta_sw"):
        load_log(_write_log(log, tmp_path / "bad.csv", drop="delta_sw"), "circle")


def test_cli_writes_outputs(tmp_path, transient_logs):
    out = tmp_path / "out"
    code = cli.main([
        "--measured", str(_write_measured(tmp_path / "measured.csv")),
        "--circle", str(_write_log(_circle_log(), tmp_path / "circle.csv")),
        "--step", str(_write_log(transient_logs[0], tmp_path / "step.csv")),
        "--out", str(out),
    ])
    assert code == 0
    names = {p.name for p in out.iterdir()}
    assert names == {"nominal-set.csv", "fit-report.csv", "circle-predicted.csv", "step-predicted.csv"}
    with (out / "nominal-set.csv").open() as f:
        assert {row["parameter"] for row in csv.DictReader(f)} == {"Cf0", "Cr0", "K_us", "Iz"}


def test_cli_blocks_on_missing_measured_row(tmp_path, capsys):
    code = cli.main([
        "--measured", str(_write_measured(tmp_path / "measured.csv", skip="lf")),
        "--circle", str(_write_log(_circle_log(), tmp_path / "circle.csv")),
        "--out", str(tmp_path / "out"),
    ])
    assert code == 1
    assert "lf" in capsys.readouterr().err
    assert not (tmp_path / "out").exists()
