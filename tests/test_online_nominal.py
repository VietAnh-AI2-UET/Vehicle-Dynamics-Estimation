"""Synthetic checks for online (a): EKF learning k, i_s, delta_off.

Truth stays in this module. The plant integrates the linear bicycle model with
1 ms midpoint steps (independent of the EKF's 10 ms RK4) and samples every 10 ms.
"""

import csv
import dataclasses
import json

import numpy as np
import pytest

from script.estimators.online.common import config as config_io
from script.estimators.online.nominal import __main__ as cli
from script.estimators.online.nominal.config import NominalOnlineConfig
from script.estimators.online.nominal.ekf import CarEkf, jacobian
from script.estimators.online.nominal.inputs import MeasuredParams, OnlineLog
from script.estimators.online.nominal.prior import NominalPrior, build_prior
from script.estimators.online.nominal.run import identify

M, LF, LR, IZ = 1600.0, 1.2, 1.6, 2800.0
CF_TRUE, CR_TRUE = 80_000.0, 90_000.0
I_S_TRUE, D_OFF_TRUE = 16.5, 0.02
I_S0 = 15.0
K_TRUE = 0.8  # prior is the truth / 0.8
DT = 0.01


def _prior(**kw) -> NominalPrior:
    base = dict(m=M, lf=LF, lr=LR, i_s0=I_S0, Iz=IZ, Cf0=CF_TRUE / K_TRUE, Cr0=CR_TRUE / K_TRUE)
    base.update(kw)
    return NominalPrior(**base)


def _plant(name: str, v_mps: float, duration: float, seed: int, amp: float | None = None) -> OnlineLog:
    """Linear bicycle at constant speed, multi-sine steering, sensor noise on r and a_y."""
    t = np.arange(0.0, duration, DT)
    rng = np.random.default_rng(seed)
    if amp is None:
        amp = min(1.0, 0.3 * (30.0 / v_mps) ** 2)
    freqs, phases = np.array([0.07, 0.19, 0.43, 0.9]), rng.uniform(0, 2 * np.pi, 4)
    sw = amp / 2.5 * sum(np.sin(2 * np.pi * f * t + p) for f, p in zip(freqs, phases))
    fine_t = np.arange(0.0, duration, 0.001)
    d = (np.interp(fine_t, t, sw) - D_OFF_TRUE) / I_S_TRUE

    def f(vy, r, d):
        Fyf = CF_TRUE * (d - (vy + LF * r) / v_mps)
        Fyr = CR_TRUE * (-(vy - LR * r) / v_mps)
        return (Fyf + Fyr) / M - v_mps * r, (LF * Fyf - LR * Fyr) / IZ, (Fyf + Fyr) / M

    vy = r = 0.0
    r_out, ay_out = np.empty(len(fine_t)), np.empty(len(fine_t))
    for k in range(len(fine_t)):
        dvy, dr, ay = f(vy, r, d[k])
        r_out[k], ay_out[k] = r, ay
        dvy2, dr2, _ = f(vy + 0.0005 * dvy, r + 0.0005 * dr, d[k])
        vy, r = vy + 0.001 * dvy2, r + 0.001 * dr2
    r_s = np.interp(t, fine_t, r_out) + rng.normal(0, 0.003, len(t))
    ay_s = np.interp(t, fine_t, ay_out) + rng.normal(0, 0.05, len(t))
    return OnlineLog(name=name, t=t, delta_sw=sw + rng.normal(0, 0.001, len(t)), r=r_s, v=np.full(len(t), v_mps), a_y=ay_s)


@pytest.fixture(scope="module")
def drive() -> list[OnlineLog]:
    return [_plant(f"v{v:.0f}", v, 60.0, seed) for seed, v in enumerate((8.0, 15.0, 25.0, 32.0, 12.0, 28.0))]


def _measured() -> MeasuredParams:
    return MeasuredParams(m=M, lf=LF, lr=LR, steering_ratio=I_S0, Iz=IZ)


def test_ekf_learns_k_i_s_and_offset(drive):
    s = identify(_measured(), _prior(), drive).summary
    assert s.final["k"] == pytest.approx(K_TRUE, rel=0.05)
    assert s.final["i_s"] == pytest.approx(I_S_TRUE, rel=0.05)
    assert s.final["delta_off"] == pytest.approx(D_OFF_TRUE, abs=0.003)
    assert s.final["Cf"] == pytest.approx(CF_TRUE, rel=0.05)


def test_trace_is_causal(drive):
    """Adding data after a point never changes the trace before it."""
    full = identify(_measured(), _prior(), drive[:2]).trace.columns
    part = identify(_measured(), _prior(), drive[:1]).trace.columns
    n = len(part["t"])
    for c in ("k", "i_s", "delta_off", "r_pred"):
        np.testing.assert_array_equal(full[c][:n], part[c])


def test_low_speed_gate_holds_parameters():
    slow = _plant("slow", 3.0, 20.0, seed=7)
    tr = identify(_measured(), _prior(), [slow]).trace.columns
    assert tr["gated"].all()
    assert np.all(tr["k"] == 1.0) and np.all(tr["i_s"] == I_S0) and np.all(tr["delta_off"] == 0.0)
    assert np.all(tr["std_k"] == tr["std_k"][0])


def test_high_lateral_acceleration_gate_holds_parameters():
    cfg = NominalOnlineConfig(ay_max=0.0)  # every sample has |a_y| > 0
    tr = identify(_measured(), _prior(), [_plant("fast", 25.0, 10.0, seed=3)], cfg).trace.columns
    assert tr["gated"].all()
    assert np.all(tr["k"] == 1.0) and np.all(tr["i_s"] == I_S0)


def test_clamps_hold(drive):
    cfg = NominalOnlineConfig(k_min=0.9, k_max=1.1, i_s_band=0.05, delta_off_max=0.005)
    tr = identify(_measured(), _prior(), drive[:3], cfg).trace.columns
    assert tr["k"].min() >= 0.9 - 1e-12 and tr["k"][-1] == pytest.approx(0.9, abs=0.01)
    assert tr["i_s"].max() <= I_S0 * 1.05 + 1e-12
    assert np.abs(tr["delta_off"]).max() <= 0.005 + 1e-12


def test_jacobian_matches_finite_difference():
    prior = _prior()
    x = np.array([0.3, 0.2, 0.9, 15.5, 0.01])
    A = jacobian(x, 0.15, 20.0, prior)
    ekf = CarEkf(prior, NominalOnlineConfig())

    def f(x):
        from script.estimators.nominal.bicycle import derivatives
        ekf.x = x.copy()
        delta = (0.15 - x[4]) / x[3]
        return np.array([*derivatives(x[0], x[1], delta, 20.0, ekf.params()), 0, 0, 0])

    for j in range(5):
        h = 1e-6 * max(1.0, abs(x[j]))
        e = np.zeros(5)
        e[j] = h
        np.testing.assert_allclose(A[:, j], (f(x + e) - f(x - e)) / (2 * h), rtol=1e-5, atol=1e-6)


def test_ay_measurement_option_runs(drive):
    s = identify(_measured(), _prior(), drive[:4], NominalOnlineConfig(use_ay=True)).summary
    assert s.final["k"] == pytest.approx(K_TRUE, rel=0.08)


def test_prior_Iz_fallback_chain():
    no_iz = MeasuredParams(m=M, lf=LF, lr=LR, steering_ratio=I_S0)
    p = build_prior(no_iz, {"Cf0": 1.0, "Cr0": 2.0, "Iz": 2500.0})
    assert (p.Iz, p.Iz_source, p.warnings) == (2500.0, "nominal-set", [])
    p = build_prior(no_iz, {"Cf0": 1.0, "Cr0": 2.0})
    assert p.Iz == pytest.approx(M * LF * LR) and p.warnings
    assert build_prior(_measured(), Cf0=1.0, Cr0=2.0).Iz_source == "measured"
    with pytest.raises(ValueError, match="Cf0"):
        build_prior(_measured())


def test_every_tuning_field_is_documented_and_json_overrides(tmp_path):
    for name, _, _, doc in config_io.tuning_rows(NominalOnlineConfig):
        assert doc, name
    path = tmp_path / "tune.json"
    path.write_text(json.dumps({"v_min": 7.5}))
    assert config_io.load(NominalOnlineConfig, path).v_min == 7.5
    path.write_text(json.dumps({"nope": 1}))
    with pytest.raises(ValueError, match="nope"):
        config_io.load(NominalOnlineConfig, path)


def _write_log(log: OnlineLog, path):
    with path.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "delta_sw", "r", "v", "a_y", "extra"])
        for i in range(len(log.t)):
            w.writerow([repr(float(getattr(log, c)[i])) for c in ("t", "delta_sw", "r", "v", "a_y")] + ["0"])


def test_cli_matches_identify(tmp_path, drive):
    seg = dataclasses.replace(drive[2], name="seg")
    _write_log(seg, tmp_path / "seg-ego.csv")
    (tmp_path / "measured.csv").write_text(f"parameter,value\nm,{M}\nlf,{LF}\nlr,{LR}\nsteering_ratio,{I_S0}\nIz,{IZ}\n")
    (tmp_path / "nominal-set.csv").write_text(f"parameter,value\nCf0,{CF_TRUE / K_TRUE}\nCr0,{CR_TRUE / K_TRUE}\n")
    out = tmp_path / "out"
    code = cli.main(["--measured", str(tmp_path / "measured.csv"), "--drive", str(tmp_path / "seg-ego.csv"),
                     "--nominal-set", str(tmp_path / "nominal-set.csv"), "--out", str(out)])
    assert code == 0
    rows = list(csv.DictReader((out / "online-nominal-summary.csv").open()))
    k_file = float(next(r for r in rows if r["parameter"] == "k")["final"])
    k_mem = identify(_measured(), _prior(), [seg]).summary.final["k"]
    assert k_file == pytest.approx(k_mem, rel=1e-5)
    assert len(list(csv.DictReader((out / "online-nominal-trace.csv").open()))) == len(seg.t)


def test_cli_reports_missing_column(tmp_path, capsys):
    (tmp_path / "bad-ego.csv").write_text("t,delta_sw,r,v\n0,0,0,10\n")
    (tmp_path / "m.csv").write_text("parameter,value\nm,1\nlf,1\nlr,1\nsteering_ratio,15\n")
    assert cli.main(["--measured", str(tmp_path / "m.csv"), "--drive", str(tmp_path / "bad-ego.csv"),
                     "--Cf0", "1", "--Cr0", "1"]) == 1
    assert "a_y" in capsys.readouterr().err


def test_standstill_gyro_offset_is_removed_not_learned_as_steering_offset(drive):
    b_r = 0.005
    t = np.arange(0.0, 5.0, DT)
    rng = np.random.default_rng(11)
    still = OnlineLog(name="still", t=t, delta_sw=np.zeros_like(t), r=b_r + rng.normal(0, 0.003, len(t)),
                      v=np.zeros_like(t), a_y=np.zeros_like(t))
    biased = [dataclasses.replace(s, r=s.r + b_r) for s in drive]
    s = identify(_measured(), _prior(), [still, *biased]).summary
    assert s.b_r == pytest.approx(b_r, abs=0.0005)
    assert s.final["delta_off"] == pytest.approx(D_OFF_TRUE, abs=0.003)
    assert s.final["k"] == pytest.approx(K_TRUE, rel=0.05)
    given = identify(_measured(), _prior(), biased, NominalOnlineConfig(yaw_bias_from_standstill=False), yaw_bias=b_r)
    assert given.summary.final["delta_off"] == pytest.approx(D_OFF_TRUE, abs=0.003)


def test_straight_road_moves_only_delta_off():
    straight = _plant("straight", 25.0, 30.0, seed=12, amp=0.02)  # |a_y| stays below ay_min_shape
    tr = identify(_measured(), _prior(), [straight]).trace.columns
    assert not tr["shape_learn"].any()
    assert np.all(tr["k"] == 1.0) and np.all(tr["i_s"] == I_S0)
    assert tr["delta_off"][-1] == pytest.approx(D_OFF_TRUE, abs=0.003)


def test_torsion_bar_twist_correction(drive):
    """Sensor angle = column angle + T_sens / k_tbar; the correction removes the twist."""
    k_tbar, rng = 115.0, np.random.default_rng(13)
    twisted = []
    for s in drive[:4]:
        T_sens = 2.0 * np.sign(s.delta_sw) + rng.normal(0, 0.05, len(s.t))  # driver holds into the turn
        twisted.append(dataclasses.replace(s, delta_sw=s.delta_sw + T_sens / k_tbar, T_sens=T_sens))
    plain = identify(_measured(), _prior(), twisted).summary.final
    fixed = identify(_measured(), _prior(), twisted, NominalOnlineConfig(k_tbar=k_tbar)).summary.final
    def err(f):
        return abs(f["k"] / K_TRUE - 1) + abs(f["i_s"] / I_S_TRUE - 1)

    assert fixed["k"] == pytest.approx(K_TRUE, rel=0.05) and fixed["i_s"] == pytest.approx(I_S_TRUE, rel=0.05)
    assert err(fixed) < 0.5 * err(plain)
    with pytest.raises(ValueError, match="T_sens"):
        identify(_measured(), _prior(), drive[:1], NominalOnlineConfig(k_tbar=k_tbar))
