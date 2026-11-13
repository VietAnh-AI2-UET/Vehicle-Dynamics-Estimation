"""Synthetic checks for EPS identification (d).

Truth stays in this module. The plant runs the same 1-mass column at 1 ms and
is sampled every 10 ms, independently of the estimator's 10 ms ``column.simulate``.
"""

import csv

import numpy as np
import pytest

from script.estimators.EPS import __main__ as cli
from script.estimators.EPS.inputs import EpsLog, input_signal, load_log
from script.estimators.EPS.run import identify

J_C, B_C, K_TB, T_FRIC, TAU_D = 0.04, 0.3, 2.0, 0.5, 0.03
DT = 0.01


def _plant(name: str, t: np.ndarray, T_EPS: np.ndarray, T_sens: np.ndarray) -> EpsLog:
    """1-mass column with Coulomb friction, 1 ms semi-implicit Euler, input delayed by TAU_D."""
    h = 0.001
    ft = np.arange(t[0], t[-1] + 1e-9, h)
    u = np.interp(ft - TAU_D, t, T_EPS) + np.interp(ft, t, T_sens)
    d = w = 0.0
    d_out, w_out = np.empty(len(ft)), np.empty(len(ft))
    for k in range(len(ft)):
        d_out[k], w_out[k] = d, w
        T = u[k] - B_C * w - K_TB * d
        if abs(w) > 1e-4:
            T -= T_FRIC * np.sign(w)
        elif abs(T) <= T_FRIC:
            T = 0.0
        else:
            T -= T_FRIC * np.sign(T)
        w_new = w + h * T / J_C
        w = 0.0 if w * w_new < 0 else w_new
        d += h * w
    return EpsLog(
        name=name, t=t,
        delta_sw=np.interp(t, ft, d_out), delta_sw_dot=np.interp(t, ft, w_out),
        T_sens=T_sens, T_EPS=T_EPS, v=np.full(len(t), 10.0),
    )


def _step() -> EpsLog:
    t = np.arange(0.0, 6.0, DT)
    return _plant("step", t, np.where((t > 1.0) & (t < 4.0), 3.0, 0.0), np.zeros(len(t)))


def _sweep() -> EpsLog:
    t = np.arange(0.0, 30.0, DT)
    f = 0.2 + (5.0 - 0.2) * t / t[-1]  # linear chirp 0.2 → 5 Hz
    return _plant("sweep", t, 3.0 * np.sin(2 * np.pi * np.cumsum(f) * DT), np.zeros(len(t)))


def _ramp() -> EpsLog:
    t = np.arange(0.0, 40.0, DT)
    return _plant("ramp", t, np.interp(t, [0, 10, 30, 40], [0, 4, -4, 0]), 0.3 * np.sin(0.5 * t))


@pytest.fixture(scope="module")
def result():
    return identify(step=_step(), sweep=_sweep(), ramp=_ramp())


def test_column_fit_recovers_truth(result):
    p = result.column.params
    assert p.J_c == pytest.approx(J_C, rel=0.1)
    assert p.B_c == pytest.approx(B_C, rel=0.1)
    assert p.k_tb == pytest.approx(K_TB, rel=0.1)
    assert p.T_fric == pytest.approx(T_FRIC, rel=0.1)  # AC-08: T_fric within 10 %
    assert p.tau_d == pytest.approx(TAU_D, rel=0.1)  # AC-08: tau_d within 10 %


def test_model_reproduces_sweep(result):
    sweep = _sweep()
    amplitude = np.max(np.abs(sweep.delta_sw))
    assert result.column.residual_rms["sweep"] <= 0.05 * amplitude  # AC-08


def test_bandwidth_matches_true_column(result):
    # True -3 dB point of J s² + B s + k, relative to the low-frequency gain 1/k
    f = np.linspace(0.05, 5.0, 5000)
    s = 2j * np.pi * f
    gain_db = 20 * np.log10(np.abs(K_TB / (J_C * s**2 + B_C * s + K_TB)))
    f_true = f[np.nonzero(gain_db < -3.0)[0][0]]
    assert result.limits.f_bw == pytest.approx(f_true, rel=0.1)  # AC-08: f_bw within 10 %


def test_rate_limit_is_max_speed(result):
    expected = max(np.max(np.abs(log.delta_sw_dot)) for log in (_step(), _sweep(), _ramp()))
    assert result.limits.delta_rate == pytest.approx(expected)


def test_without_sweep_f_bw_is_none():
    assert identify(step=_step()).limits.f_bw is None


def test_input_signal_needs_T_req_in_every_log():
    a, b = _step(), _ramp()
    assert input_signal([a, b]) == "T_EPS"
    a.T_req = a.T_EPS
    assert input_signal([a, b]) == "T_EPS"
    b.T_req = b.T_EPS
    assert input_signal([a, b]) == "T_req"


def test_no_log_is_an_error():
    with pytest.raises(ValueError, match="no EPS log"):
        identify()


def _write_log(path, log, drop=None, blank=None):
    cols = ["t", "delta_sw", "delta_sw_dot", "T_sens", "T_EPS", "v"]
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow([c for c in cols if c != drop])
        for k in range(len(log.t)):
            w.writerow(["" if (c == blank and k == 5) else getattr(log, c)[k] for c in cols if c != drop])


def test_missing_column_names_it(tmp_path):
    p = tmp_path / "step.csv"
    _write_log(p, _step(), drop="T_EPS")
    with pytest.raises(ValueError, match="T_EPS"):
        load_log(p, "step")


def test_empty_cell_is_an_error(tmp_path):
    p = tmp_path / "step.csv"
    _write_log(p, _step(), blank="T_sens")
    with pytest.raises(ValueError, match="T_sens"):
        load_log(p, "step")


def test_cli_writes_outputs(tmp_path):
    p = tmp_path / "step-ego.csv"
    _write_log(p, _step())
    out = tmp_path / "out"
    assert cli.main(["--step", str(p), "--out", str(out)]) == 0

    with (out / "eps-parameters.csv").open() as f:
        names = [row["parameter"] for row in csv.DictReader(f)]
    assert names == ["J_c", "B_c", "k_tb", "T_fric", "tau_d", "delta_rate"]  # no f_bw without a sweep

    with (out / "fit-report.csv").open() as f:
        report = {row["parameter"]: row for row in csv.DictReader(f)}
    assert "motor torque to angle only" in report["tau_d"]["note"]  # FR-U12
    assert report["residual_step"]["residual_rms"] != ""

    with (out / "step-predicted.csv").open() as f:
        assert next(csv.reader(f)) == ["t", "delta_sw_pred"]
