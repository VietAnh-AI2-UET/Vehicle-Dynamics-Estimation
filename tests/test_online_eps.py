"""Synthetic checks for online (d): TLS line fit, buckets, gates, clamps, batch prior."""

import csv

import numpy as np
import pytest

from script.estimators.online.EPS import __main__ as cli
from script.estimators.online.EPS.buckets import Buckets
from script.estimators.online.EPS.config import EpsOnlineConfig
from script.estimators.online.EPS.inputs import EpsOnlineLog, from_table
from script.estimators.online.EPS.learner import LatPrior
from script.estimators.online.EPS.run import identify, identify_prior
from script.estimators.online.EPS.tls import control_u, fit_line, lat_params
from script.estimators.online.common import config as config_io

K_LAT, U_FR, T_MAX, V = 6.0, 0.005, 10.0, 22.0  # small friction: friction tilts the TLS line (see ARCHITECTURE.md)
DT = 0.01


def _drive(name: str, duration: float, seed: int, v: float = V, driver: float = 0.0, a_amp: float = 2.5) -> EpsOnlineLog:
    """Lateral acceleration wandering left and right; torque follows u = a/K + u_fr·sign(a) + noise."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, duration, DT)
    a = a_amp * np.sin(2 * np.pi * 0.05 * t + rng.uniform(0, 6)) * np.abs(np.sin(2 * np.pi * 0.013 * t + 1))
    u = a / K_LAT + U_FR * np.sign(a) + rng.normal(0, 0.005, len(t))
    a_meas = a + rng.normal(0, 0.03, len(t))
    T_sens = rng.normal(0, 0.05, len(t)) + driver
    return EpsOnlineLog(name=name, t=t, v=np.full(len(t), v), r=a_meas / v, delta_sw_dot=np.gradient(a, DT) / 5.0,
                        T_EPS=u * T_MAX, T_sens=T_sens)


def test_tls_recovers_slope_with_noise_on_both_axes():
    rng = np.random.default_rng(0)
    a_true = rng.uniform(-3, 3, 5000)
    u_true = 0.1 * a_true + 0.01
    line = fit_line(a_true + rng.normal(0, 0.1, 5000), u_true + rng.normal(0, 0.01, 5000), u_scale=10.0)
    assert line.slope == pytest.approx(0.1, rel=0.01)
    assert line.intercept == pytest.approx(0.01, abs=0.002)
    ols = np.polyfit(a_true + rng.normal(0, 0.5, 5000), u_true, 1)[0]
    tls = fit_line(a_true + rng.normal(0, 0.5, 5000), u_true + rng.normal(0, 0.05, 5000), u_scale=10.0).slope
    assert abs(tls - 0.1) < abs(ols - 0.1)  # ordinary least squares is biased low; TLS is not


def test_lat_params_and_control_law():
    line = fit_line(np.array([-2.0, 0.0, 2.0]), np.array([-0.5, 0.0, 0.5]))
    K, fr = lat_params(line, 1.5)
    assert K == pytest.approx(4.0) and fr == pytest.approx(0.0, abs=1e-12)
    np.testing.assert_allclose(control_u(np.array([4.0, -4.0]), 4.0, 0.1), [1.1, -1.1])


def test_buckets_ring_buffer_and_ready():
    b = Buckets([-1.0, 0.0, 1.0], max_points=3)
    for a in (-0.5, -0.4, -0.3, -0.2):
        b.add(a, a)
    assert b.count.tolist() == [3, 0]
    assert sorted(b.points()[0].tolist()) == pytest.approx([-0.4, -0.3, -0.2])  # oldest replaced
    assert b.add(5.0, 0.0) == -1
    assert not b.ready(1, 1)
    b.add(0.5, 0.5)
    assert b.ready(1, 4) and not b.ready(1, 5)


def test_online_fit_recovers_K_lat_and_holds_until_ready():
    seg = _drive("drive", 300.0, 1)
    res = identify([seg], LatPrior(K_lat0=5.0, u_fr0=0.025), EpsOnlineConfig(sanity_band=0.5))
    c = res.trace.columns
    first = np.flatnonzero(c["fitted"] > 0)[0]
    assert np.all(c["K_lat"][:first] == 5.0)  # prior held before the first fit
    assert c["accepted"][: first + 1].sum() >= 4000
    assert c["K_lat"][-1] == pytest.approx(K_LAT, rel=0.05)
    assert c["u_fr"][-1] > 0
    assert res.t_first_fit == pytest.approx(c["t"][first])
    assert any("T_req" in w for w in res.warnings) and any("roll" in w for w in res.warnings)


def test_sanity_band_clamps_to_prior():
    res = identify([_drive("drive", 200.0, 2)], LatPrior(K_lat0=3.0, u_fr0=0.01), EpsOnlineConfig(sanity_band=0.3))
    assert res.trace.columns["K_lat"][-1] == pytest.approx(3.9)  # 6.0 clamped to 3.0·1.3
    assert res.trace.columns["u_fr"][-1] <= 0.013 + 1e-12


def test_not_enough_points_keeps_prior():
    res = identify([_drive("short", 20.0, 3)], LatPrior(K_lat0=5.0, u_fr0=0.02))
    assert res.t_first_fit is None and np.all(res.trace.columns["K_lat"] == 5.0)


def test_speed_and_driver_gates():
    slow = _drive("slow", 30.0, 4, v=10.0)
    hands = _drive("hands", 30.0, 5, driver=2.0)
    c = identify([slow, hands]).trace.columns
    assert c["accepted"].sum() == 0
    c = identify([hands], driver_gate=False).trace.columns
    assert c["accepted"].sum() > 0


def test_ecu_driver_torque_gate():
    seg = _drive("d", 10.0, 6)
    seg.T_driver_ecu = np.full(len(seg.t), 3.0)
    assert identify([seg]).trace.columns["accepted"].sum() == 0


def test_steering_rate_gate():
    seg = _drive("d", 10.0, 6)
    seg.delta_sw_dot = np.full(len(seg.t), 1.0)
    assert identify([seg]).trace.columns["accepted"].sum() == 0
    assert identify([seg], config=EpsOnlineConfig(steer_rate_max=2.0)).trace.columns["accepted"].sum() > 0


def test_lag_shifts_torque():
    seg = _drive("d", 10.0, 7)
    c = identify([seg], config=EpsOnlineConfig(lag=0.1)).trace.columns
    assert np.isnan(c["u"][:10]).all()
    assert c["u"][10] == pytest.approx(seg.T_EPS[0] / T_MAX)


def test_batch_prior_uses_same_fit_and_skips_slow_logs():
    fast, slow = _drive("sweep", 120.0, 8), _drive("ramp", 60.0, 9, v=3.0)
    fit = identify_prior([fast, slow])
    assert fit.points_per_log["ramp"] == 0 and fit.points_per_log["sweep"] > 0
    expected = lat_params(fit_line(fit.a_lat, fit.u), EpsOnlineConfig().friction_factor)
    assert (fit.prior.K_lat0, fit.prior.u_fr0) == pytest.approx(expected)
    assert fit.prior.K_lat0 == pytest.approx(K_LAT, rel=0.05)


def test_from_table_requires_columns_and_ignores_nan_optional():
    seg = _drive("d", 1.0, 0)
    table = {c: getattr(seg, c) for c in ("t", "v", "r", "delta_sw_dot", "T_EPS", "T_sens")}
    table["T_req"] = np.full(len(seg.t), np.nan)
    assert from_table(table, "d").T_req is None
    del table["T_sens"]
    with pytest.raises(ValueError, match="T_sens"):
        from_table(table, "d")


def test_every_tuning_field_is_documented():
    for name, _, _, doc in config_io.tuning_rows(EpsOnlineConfig):
        assert doc, name


def _write(seg: EpsOnlineLog, path):
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "v", "r", "delta_sw_dot", "T_EPS", "T_sens"])
        for i in range(len(seg.t)):
            w.writerow([repr(float(getattr(seg, c)[i])) for c in ("t", "v", "r", "delta_sw_dot", "T_EPS", "T_sens")])


def test_cli_prior_then_drive_matches_memory(tmp_path):
    iso, drive = _drive("sweep", 100.0, 10), _drive("drive", 120.0, 11)
    _write(iso, tmp_path / "sweep-ego.csv")
    _write(drive, tmp_path / "drive-ego.csv")
    out = tmp_path / "out"
    assert cli.main(["--sweep", str(tmp_path / "sweep-ego.csv"), "--drive", str(tmp_path / "drive-ego.csv"),
                     "--out", str(out)]) == 0
    rows = {r["parameter"]: r["value"] for r in csv.DictReader((out / "online-eps-summary.csv").open())}
    prior = identify_prior([iso]).prior
    mem = identify([drive], prior).trace.columns
    assert float(rows["K_lat"]) == pytest.approx(mem["K_lat"][-1], rel=1e-5)
    assert float(rows["K_lat0"]) == pytest.approx(prior.K_lat0, rel=1e-5)
    assert (out / "online-eps-prior.csv").exists() and (out / "online-eps-points.csv").exists()


def test_cli_needs_something_to_do(capsys):
    assert cli.main([]) == 1
    assert "nothing to do" in capsys.readouterr().err


def test_non_physical_prior_is_never_a_band():
    """A negative K_lat0 (failed ISO fit) must not clamp the online value to nonsense."""
    res = identify([_drive("drive", 200.0, 12)], LatPrior(K_lat0=-57.0, u_fr0=0.1), EpsOnlineConfig(sanity_band=0.3))
    c = res.trace.columns
    assert c["K_lat"][-1] == pytest.approx(K_LAT, rel=0.05)
    assert c["K_lat"][-1] == pytest.approx(c["K_lat_fit"][-1])


def test_batch_prior_rejects_a_falling_line():
    seg = _drive("sweep", 120.0, 13)
    seg.T_EPS = -seg.T_EPS  # torque falls as cornering grows
    fit = identify_prior([seg])
    assert fit.prior.K_lat0 is None and fit.prior.u_fr0 is None
    assert fit.raw is not None and fit.raw[0] < 0


def test_trace_keeps_raw_fit_next_to_clamped_value():
    c = identify([_drive("drive", 200.0, 2)], LatPrior(K_lat0=3.0, u_fr0=0.01)).trace.columns
    assert c["K_lat"][-1] == pytest.approx(3.9) and c["K_lat_fit"][-1] == pytest.approx(K_LAT, rel=0.05)
