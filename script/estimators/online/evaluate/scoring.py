"""Scores one online run against known truth: final error, time to settle within a band, wobble after settling."""

import numpy as np

from ..nominal.trace import settle_time


def score_param(t: np.ndarray, est: np.ndarray, true: float, band: float) -> dict[str, float | None]:
    """Scores one parameter trace.

    Args:
        t: Drive time in s.
        est: Estimate per sample.
        true: True value.
        band: Allowed absolute error for "settled" (e.g. 5 % of the true value).

    Returns:
        ``final``, ``err`` (final − true), ``err_pct`` (None when true is 0),
        ``t_settle`` (time from which the error stays inside the band, or None),
        ``wobble`` (std of the estimate after settling, or over the last 30 % if never settled).
    """
    err = est - true
    t_settle = settle_time(t, np.abs(err) <= band)
    tail = t >= t_settle if t_settle is not None else t >= t[0] + 0.7 * (t[-1] - t[0])
    return {
        "final": float(est[-1]),
        "err": float(err[-1]),
        "err_pct": float(100 * err[-1] / true) if true else None,
        "t_settle": t_settle,
        "wobble": float(np.std(est[tail])),
    }


def eps_reference(segments: list[tuple[dict, dict, dict]], config) -> tuple[float, float, int] | None:
    """Reference ``K_lat``, ``u_fr`` for online (d): the same gates and TLS fit on clean simulator signals.

    ``K_lat`` is not a simulator parameter but the result of a fit, so its reference is the fit the
    online estimator would reach with perfect sensors and a perfect driver gate:
    ``a_lat = gt speed · r_ref − g · sin(bank_ref)``, ``u = T_EPS_ref / t_max``, driver gate from
    ``hands_on_ref``. Scoring only: never fed to the estimator.

    Args:
        segments: Per drive segment ``(ego, gt, refs)`` tables from the Log Loader (with gt and sim truth).
        config: ``EpsOnlineConfig`` (gates, bucket edges, ``t_max``, friction factor).

    Returns:
        ``(K_lat, u_fr, n_points)``, or None when the reference columns are missing or no point passes.
    """
    from ..EPS.points import G
    from ..EPS.tls import fit_line, lat_params

    lo, hi = config.bucket_bounds[0], config.bucket_bounds[-1]
    a_all, u_all = [], []
    for ego, gt, refs in segments:
        if gt is None or any(c not in refs for c in ("r_ref", "T_EPS_ref", "hands_on_ref")):
            continue
        v = gt["gt_v"]
        bank = np.nan_to_num(refs["bank_ref"]) if "bank_ref" in refs else np.zeros_like(v)
        a = v * refs["r_ref"] - G * np.sin(bank)
        u = refs["T_EPS_ref"] / config.t_max
        keep = ((v >= config.v_min) & (np.nan_to_num(refs["hands_on_ref"], nan=1.0) == 0)
                & (np.abs(ego["delta_sw_dot"]) <= config.steer_rate_max) & (a >= lo) & (a < hi)
                & np.isfinite(a) & np.isfinite(u))
        a_all.append(a[keep])
        u_all.append(u[keep])
    if not a_all:
        return None
    a, u = np.concatenate(a_all), np.concatenate(u_all)
    line = fit_line(a, u, config.u_scale) if len(a) >= 2 else None
    lat = lat_params(line, config.friction_factor) if line is not None else None
    return (lat[0], lat[1], len(a)) if lat is not None else None
