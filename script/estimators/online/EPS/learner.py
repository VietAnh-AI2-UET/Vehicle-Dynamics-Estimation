"""Online loop: every sample, store accepted points in buckets; every fit period, refit and clamp."""

from dataclasses import dataclass, field

import numpy as np

from ..common.limits import band, clamp
from .buckets import Buckets
from .config import EpsOnlineConfig
from .inputs import EpsOnlineLog
from .points import sample_points
from .tls import fit_line, lat_params


@dataclass
class LatPrior:
    """Offline values: start values and centre of the ±sanity band. Fields None = no prior, no band."""

    K_lat0: float | None = None
    u_fr0: float | None = None


@dataclass
class EpsTrace:
    """Per-sample history over the whole drive.

    Attributes:
        columns: ``t``, ``segment``, ``K_lat``, ``u_fr``, ``fitted``, ``accepted``, ``a_lat``, ``u``, ``n_b<i>``.
        points: Accepted points: ``t``, ``a_lat``, ``u``, ``bucket``.
        segment_names: Segment names; column ``segment`` holds the index.
    """

    columns: dict[str, np.ndarray]
    points: dict[str, np.ndarray]
    segment_names: list[str] = field(default_factory=list)


def run_drive(
    segments: list[EpsOnlineLog], input_signal: str, prior: LatPrior, config: EpsOnlineConfig, driver_gate: bool = True
) -> EpsTrace:
    """Runs the online fit over every sample of every segment, in time order.

    Until the first valid fit, K_lat and u_fr hold the prior values (NaN without a prior).
    After each fit they are clamped to ``prior · (1 ± sanity_band)``. A failed fit keeps the old values.
    Non-positive prior values are ignored (``usable_prior``). ``K_lat_fit``, ``u_fr_fit`` keep the raw fit.

    Args:
        segments: Drive segments in order.
        input_signal: ``"T_req"`` or ``"T_EPS"``.
        prior: Offline values.
        config: Tuning.
        driver_gate: False disables the driver gate (study only).

    Returns:
        The trace.
    """
    store = Buckets(config.bucket_bounds, config.bucket_max_points)
    nb = store.n_buckets
    n = sum(len(s.t) for s in segments)
    names = ["t", "segment", "K_lat", "u_fr", "K_lat_fit", "u_fr_fit", "fitted", "accepted", "a_lat", "u"]
    names += [f"n_b{i}" for i in range(nb)]
    cols = {c: np.empty(n) for c in names}
    pts = {c: [] for c in ("t", "a_lat", "u", "bucket")}
    prior = usable_prior(prior)
    K_lat = prior.K_lat0 if prior.K_lat0 is not None else np.nan
    u_fr = prior.u_fr0 if prior.u_fr0 is not None else np.nan
    K_fit = u_fit = np.nan  # last raw TLS result, before the band
    fitted, next_fit = False, -np.inf
    i, t_end = 0, 0.0
    for s_idx, seg in enumerate(segments):
        sp = sample_points(seg, input_signal, config, driver_gate)
        dt0 = float(np.median(np.diff(seg.t))) if len(seg.t) > 1 else 0.01
        shift = (t_end + dt0 - seg.t[0]) if s_idx else -seg.t[0]
        for j in range(len(seg.t)):
            t = float(seg.t[j]) + shift
            accepted = bool(sp.accepted[j])
            if accepted:
                b = store.add(float(sp.a_lat[j]), float(sp.u[j]))
                accepted = b >= 0
                if accepted:
                    for c, val in (("t", t), ("a_lat", sp.a_lat[j]), ("u", sp.u[j]), ("bucket", b)):
                        pts[c].append(val)
            if t >= next_fit and store.ready(config.bucket_min_points, config.min_points_total):
                next_fit = t + config.fit_period
                new = _fit(store, prior, config)
                if new is not None:
                    K_lat, u_fr, K_fit, u_fit = new
                    fitted = True
            cols["t"][i], cols["segment"][i] = t, s_idx
            cols["K_lat"][i], cols["u_fr"][i], cols["fitted"][i], cols["accepted"][i] = K_lat, u_fr, fitted, accepted
            cols["K_lat_fit"][i], cols["u_fr_fit"][i] = K_fit, u_fit
            cols["a_lat"][i], cols["u"][i] = sp.a_lat[j], sp.u[j]
            for b in range(nb):
                cols[f"n_b{b}"][i] = store.count[b]
            i += 1
        t_end = cols["t"][i - 1]
    return EpsTrace(columns=cols, points={c: np.array(v) for c, v in pts.items()}, segment_names=[s.name for s in segments])


def usable_prior(prior: LatPrior) -> LatPrior:
    """Drops prior values that cannot be physical, so they never become a start value or a band.

    A torque that grows the other way from cornering (``K_lat0 ≤ 0``) or a negative friction
    is a failed fit, not a car property; a band around it would lock the online value to nonsense.

    Args:
        prior: Offline values.

    Returns:
        The prior with each non-positive value replaced by None.
    """
    ok = lambda x: x is not None and np.isfinite(x) and x > 0  # noqa: E731
    return LatPrior(K_lat0=prior.K_lat0 if ok(prior.K_lat0) else None,
                    u_fr0=prior.u_fr0 if ok(prior.u_fr0) else None)


def _fit(store: Buckets, prior: LatPrior, config: EpsOnlineConfig) -> tuple[float, float, float, float] | None:
    """Fits the stored points; returns ``(K_lat, u_fr)`` clamped to the prior band, then the raw fit."""
    a, u = store.points()
    line = fit_line(a, u, config.u_scale)
    lat = lat_params(line, config.friction_factor) if line is not None else None
    if lat is None:
        return None
    K_fit, u_fit = lat
    K_lat, u_fr = K_fit, u_fit
    if prior.K_lat0 is not None:
        K_lat = clamp(K_lat, *band(prior.K_lat0, config.sanity_band))
    if prior.u_fr0 is not None:
        u_fr = clamp(u_fr, *band(prior.u_fr0, config.sanity_band))
    return K_lat, u_fr, K_fit, u_fit
