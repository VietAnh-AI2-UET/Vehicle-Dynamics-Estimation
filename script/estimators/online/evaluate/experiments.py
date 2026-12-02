"""The experiments. Estimators get ego tables only; truth is used after each run, for scoring.

Faults are injected into copies of the ego tables (steering offset) or into the
prior (wrong i_s0, wrong Cf0/Cr0), never into the estimator code.
"""

from dataclasses import dataclass, field, replace

import numpy as np

from ...nominal import inputs as off_inputs
from ...nominal import run as off_run
from ...nominal.bicycle import BicycleParams, understeer_gradient
from ..EPS import inputs as eps_inputs
from ..EPS import run as eps_run
from ..EPS.config import EpsOnlineConfig
from ..EPS.learner import LatPrior
from ..EPS.points import sample_points
from ..EPS.prior import fit_prior
from ..EPS.tls import control_u, fit_line, lat_params
from ..nominal import inputs as on_inputs
from ..nominal import run as on_run
from ..nominal.config import NominalOnlineConfig
from ..nominal.prior import NominalPrior, build_prior
from .data import SimData
from .scoring import score_param

# The "normal drive": everyday driving at several speeds, built from the closed-loop and open-loop scenarios.
DRIVE: tuple[str, ...] = ("straight", "lane_keep", "circle", "driver_override", "lane_keep", "circle")
CLOSED_LOOP_DRIVE: tuple[str, ...] = ("lane_keep", "driver_override", "lane_keep", "driver_override")
ISO_EPS: tuple[str, ...] = ("step_steer", "sine_sweep", "slow_ramp")
OFFSET = 0.03  # injected steering-angle offset, rad (≈ 1.7°)
SETTLE_PCT = 0.05


@dataclass
class NominalRun:
    """One online (a) run and its scores."""

    label: str
    result: on_run.NominalOnlineResult
    truth: dict[str, float]
    scores: dict[str, dict] = field(default_factory=dict)


def truth_values(sim: SimData, offset: float) -> dict[str, float]:
    """True values of what online (a) estimates (scoring only)."""
    m = sim.measured
    p = BicycleParams(m=m.m, Iz=sim.truth["Iz"], lf=m.lf, lr=m.lr, Cf=sim.truth["Cf0"], Cr=sim.truth["Cr0"], steering_ratio=m.steering_ratio)
    i_s = sim.truth.get("steering_ratio", m.steering_ratio)  # reference row when the sim writes it
    return {"Cf": sim.truth["Cf0"], "Cr": sim.truth["Cr0"], "i_s": i_s, "delta_off": sim.truth.get("delta_off", 0.0) + offset,
            "K_us": understeer_gradient(p)}


def offline_baseline(sim: SimData) -> off_run.NominalResult:
    """Offline (a) on the ISO logs: circle, step, sweep."""
    return off_run.identify(
        sim.measured,
        circle=off_inputs.from_table(sim.ego["circle"], "circle"),
        step=off_inputs.from_table(sim.ego["step_steer"], "step"),
        sweep=off_inputs.from_table(sim.ego["sine_sweep"], "sweep"),
    )


def segments(sim: SimData, names: tuple[str, ...], offset: float) -> list[on_inputs.OnlineLog]:
    """Online (a) segments with a steering offset added to the measured angle."""
    out = []
    for name in names:
        table = dict(sim.ego[name])
        table["delta_sw"] = table["delta_sw"] + offset
        out.append(on_inputs.from_table(table, name))
    return out


def run_nominal(label: str, sim: SimData, prior: NominalPrior, names: tuple[str, ...], offset: float = OFFSET, yaw_bias=None,
                config: NominalOnlineConfig | None = None) -> NominalRun:
    """Runs online (a) on a drive and scores Cf, Cr, i_s, delta_off and K_us."""
    res = on_run.identify(sim.measured, prior, segments(sim, names, offset), config, yaw_bias=yaw_bias)
    truth = truth_values(sim, offset)
    c = res.trace.columns
    scores = {
        "Cf": score_param(c["t"], c["Cf"], truth["Cf"], SETTLE_PCT * truth["Cf"]),
        "Cr": score_param(c["t"], c["Cr"], truth["Cr"], SETTLE_PCT * truth["Cr"]),
        "i_s": score_param(c["t"], c["i_s"], truth["i_s"], SETTLE_PCT * truth["i_s"]),
        "delta_off": score_param(c["t"], c["delta_off"], truth["delta_off"], SETTLE_PCT * max(abs(offset), 0.03)),
    }
    kus = res.summary.K_us
    scores["K_us"] = {"final": kus, "err": kus - truth["K_us"], "err_pct": 100 * (kus - truth["K_us"]) / truth["K_us"],
                      "t_settle": None, "wobble": None}
    return NominalRun(label=label, result=res, truth=truth, scores=scores)


def prior_from(sim: SimData, Cf0: float, Cr0: float, Iz: float, i_s0: float | None = None) -> NominalPrior:
    """Prior with the measured values, the given stiffnesses and optionally a different i_s0."""
    m = sim.measured if i_s0 is None else replace(sim.measured, steering_ratio=i_s0)
    return build_prior(m, {"Cf0": Cf0, "Cr0": Cr0, "Iz": Iz})


def standstill_yaw_bias(sim: SimData) -> float:
    """Gyro offset from the standstill part of the straight log (ego only), handed to single-scenario runs."""
    e = sim.ego["straight"]
    still = np.abs(e["v"]) < 0.1
    return float(np.mean(e["r"][still]))


def nominal_experiments(sim: SimData) -> dict:
    """Main drive, wrong i_s0, excitation per scenario, wrong stiffness prior."""
    off = offline_baseline(sim)
    n = off.nominal
    base = prior_from(sim, n.Cf0, n.Cr0, n.Iz)
    out = {"offline": off, "runs": {}, "excitation": [], "wrong_prior": []}
    out["runs"]["main"] = run_nominal("drive, prior = offline ISO", sim, base, DRIVE)
    out["runs"]["i_s0+10%"] = run_nominal("drive, i_s0 +10 %", sim, prior_from(sim, n.Cf0, n.Cr0, n.Iz, 1.1 * sim.measured.steering_ratio), DRIVE)
    out["runs"]["no_offset"] = run_nominal("drive, no injected offset", sim, base, DRIVE, offset=0.0)
    # Torsion-bar twist correction. k_tbar comes from the simulator reference here, i.e. assumed known
    # (datasheet); it is a fixed column constant, not something the estimator learns.
    twist = NominalOnlineConfig(k_tbar=sim.truth["k_tbar"])
    out["runs"]["twist"] = run_nominal("drive, twist correction (k_tbar known)", sim, base, DRIVE, config=twist)

    # Which scenario teaches which parameter: start every parameter wrong, run one scenario alone.
    t = sim.truth
    bad = prior_from(sim, 1.2 * t["Cf0"], 1.2 * t["Cr0"], n.Iz, 1.1 * sim.measured.steering_ratio)
    b_r = standstill_yaw_bias(sim)
    for name in ("straight", "circle", "step_steer", "sine_sweep", "lane_keep", "driver_override"):
        r = run_nominal(name, sim, bad, (name,), yaw_bias=None if name == "straight" else b_r)
        start = {"Cf": 1.2 * t["Cf0"], "i_s": 1.1 * sim.measured.steering_ratio, "delta_off": 0.0}
        row = {"scenario": name, "learn_fraction": r.result.summary.learn_fraction,
               "shape_fraction": float(np.mean(r.result.trace.columns["shape_learn"]))}
        for p in ("Cf", "i_s", "delta_off"):
            e0 = abs(start[p] - r.truth[p])
            e1 = abs(r.scores[p]["err"])
            row[f"{p}_err_start"], row[f"{p}_err_end"] = e0, e1
            row[f"{p}_learned"] = e1 < 0.5 * e0
        out["excitation"].append(row)

    # Wrong stiffness prior: same ratio, and different ratio.
    for fcf, fcr in ((0.8, 0.8), (1.2, 1.2), (1.2, 0.8), (0.8, 1.2)):
        r = run_nominal(f"Cf0×{fcf}, Cr0×{fcr}", sim, prior_from(sim, fcf * t["Cf0"], fcr * t["Cr0"], n.Iz), DRIVE, config=twist)
        out["wrong_prior"].append({"label": r.label, "Cf0_factor": fcf, "Cr0_factor": fcr,
                                   "k_final": r.result.summary.final["k"],
                                   "Cf_err_pct": r.scores["Cf"]["err_pct"], "Cr_err_pct": r.scores["Cr"]["err_pct"],
                                   "K_us_err_pct": r.scores["K_us"]["err_pct"], "i_s_err_pct": r.scores["i_s"]["err_pct"]})
    return out


def eps_experiments(sim: SimData) -> dict:
    """Batch prior, online on the normal drive and on closed-loop driving, driver-gate effect, control-law check."""
    cfg = EpsOnlineConfig()
    seg = {name: eps_inputs.from_table(sim.ego[name], name) for name in sim.ego}
    out = {}
    prior_fit = eps_run.identify_prior([seg[n] for n in ISO_EPS], cfg)
    out["prior"] = prior_fit
    out["prior_per_log"] = {n: _batch(seg[n], cfg) for n in ISO_EPS + ("circle", "lane_keep", "driver_override")}
    out["drive"] = eps_run.identify([seg[n] for n in DRIVE], prior_fit.prior, cfg)
    loose = replace(cfg, min_points_total=1500, bucket_min_points=50)
    out["closed_loop"] = eps_run.identify([seg[n] for n in CLOSED_LOOP_DRIVE], LatPrior(), loose)
    out["closed_loop_cfg"] = loose
    gate = {}
    for on in (True, False):
        sp = sample_points(seg["driver_override"], "T_EPS", cfg, driver_gate=on)
        line = fit_line(sp.a_lat[sp.accepted], sp.u[sp.accepted])
        K, fr = lat_params(line, cfg.friction_factor)
        gate["on" if on else "off"] = {"n": int(sp.accepted.sum()), "K_lat": K, "u_fr": fr}
    out["driver_gate"] = gate
    pts = out["closed_loop"].trace.points
    c = out["closed_loop"].trace.columns
    check = {}
    for label, K, fr in (("online closed-loop", c["K_lat"][-1], c["u_fr"][-1]),
                         ("offline batch prior", prior_fit.prior.K_lat0, prior_fit.prior.u_fr0)):
        if K is None or not np.isfinite(K):
            continue
        check[label] = float(np.sqrt(np.mean((pts["u"] - control_u(pts["a_lat"], K, fr)) ** 2)))
    out["control_check_rms_u"] = check
    return out


def _batch(log, cfg: EpsOnlineConfig) -> dict:
    """K_lat, u_fr from one log alone (same gates and TLS)."""
    f = fit_prior([log], "T_EPS", cfg, min_points=50)
    return {"n": len(f.a_lat), "K_lat": f.prior.K_lat0, "u_fr": f.prior.u_fr0}
