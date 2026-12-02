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
