"""Batch K_lat0, u_fr0 from ISO test logs (step / sine sweep / slow ramp), with the same gates and TLS as online."""

from dataclasses import dataclass, field

import numpy as np

from .config import EpsOnlineConfig
from .inputs import EpsOnlineLog
from .learner import LatPrior, usable_prior
from .points import sample_points
from .tls import fit_line, lat_params


@dataclass
class PriorFit:
    """Result of the batch fit.

    Attributes:
        prior: ``K_lat0``, ``u_fr0``. None when no log had enough points, or when the line came out
            non-physical (``K_lat0 ≤ 0``: torque falling as cornering grows), see ``raw``.
        raw: The fitted ``(K_lat, u_fr)`` before that check, or None without a fit.
        input_signal: Torque used.
        points_per_log: Accepted points per log name (0 shows a log the gates removed, e.g. slow ramp).
        a_lat, u: Accepted points, for plotting.
    """

    prior: LatPrior
    input_signal: str
    raw: tuple[float, float] | None = None
    points_per_log: dict[str, int] = field(default_factory=dict)
    a_lat: np.ndarray = field(default_factory=lambda: np.empty(0))
    u: np.ndarray = field(default_factory=lambda: np.empty(0))


def fit_prior(logs: list[EpsOnlineLog], input_signal: str, config: EpsOnlineConfig, min_points: int = 200) -> PriorFit:
    """Pools the accepted points of every ISO log and fits one TLS line.

    No buckets here: the test logs are short and planned, not normal driving.
    Points outside the outer bucket edges are still dropped, as online.

    Args:
        logs: ISO test logs.
        input_signal: ``"T_req"`` or ``"T_EPS"``.
        config: Tuning (same gates as online).
        min_points: Fewer pooled points than this → no prior.

    Returns:
        The batch fit.
    """
    lo, hi = config.bucket_bounds[0], config.bucket_bounds[-1]
    a_all, u_all, counts = [], [], {}
    for log in logs:
        sp = sample_points(log, input_signal, config)
        keep = sp.accepted & (sp.a_lat >= lo) & (sp.a_lat < hi)
        counts[log.name] = int(keep.sum())
        a_all.append(sp.a_lat[keep])
        u_all.append(sp.u[keep])
    a, u = (np.concatenate(a_all), np.concatenate(u_all)) if logs else (np.empty(0), np.empty(0))
    prior, raw = LatPrior(), None
    if len(a) >= min_points:
        line = fit_line(a, u, config.u_scale)
        lat = lat_params(line, config.friction_factor) if line is not None else None
        if lat is not None:
            raw = lat
            prior = usable_prior(LatPrior(K_lat0=lat[0], u_fr0=lat[1]))
            if prior.K_lat0 is None:  # no usable line: its friction is meaningless too
                prior = LatPrior()
    return PriorFit(prior=prior, input_signal=input_signal, points_per_log=counts, a_lat=a, u=u, raw=raw)
