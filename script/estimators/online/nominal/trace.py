"""Runs the EKF over a whole drive sample by sample, and summarises the result."""

from dataclasses import dataclass, field

import numpy as np

from ...nominal.bicycle import understeer_gradient
from .config import NominalOnlineConfig
from .ekf import D_OFF, I_S, K, CarEkf
from .inputs import OnlineLog
from .prior import NominalPrior

TRACE_COLUMNS: tuple[str, ...] = (
    "t", "segment", "k", "i_s", "delta_off", "Cf", "Cr",
    "std_k", "std_i_s", "std_delta_off", "gated", "shape_learn", "b_r", "r_pred", "r_meas",
)


@dataclass
class NominalTrace:
    """Per-sample history over the whole drive. ``t`` runs on across segments.

    Attributes:
        columns: Column name → values, keys as in ``TRACE_COLUMNS``.
        segment_names: Name of each segment; column ``segment`` holds the index.
    """

    columns: dict[str, np.ndarray]
    segment_names: list[str] = field(default_factory=list)


@dataclass
class NominalSummary:
    """End-of-drive values.

    Attributes:
        final: Final ``k``, ``i_s``, ``delta_off``, ``Cf``, ``Cr``.
        std: Final std of ``k``, ``i_s``, ``delta_off``.
        t_converged: Drive time after which each std stays below its threshold, or None.
        K_us: Understeer gradient from the final ``Cf``, ``Cr``, in rad/(m/s²).
        K_us_prior: Same from ``Cf0``, ``Cr0``.
        learn_fraction: Share of samples where learning was on.
        b_r: Gyro offset removed at the end of the drive, in rad/s.
    """

    final: dict[str, float]
    std: dict[str, float]
    t_converged: dict[str, float | None]
    K_us: float
    K_us_prior: float
    learn_fraction: float
    b_r: float = 0.0


def run_drive(ekf: CarEkf, segments: list[OnlineLog]) -> NominalTrace:
    """Feeds every sample of every segment to the filter, in time order.

    Drive time continues across segments (each segment is shifted to start
    one sample after the previous one ended).

    Args:
        ekf: The filter (its parameters carry over between calls).
        segments: Drive segments in order.

    Returns:
        The trace.
    """
    n = sum(len(s.t) for s in segments)
    cols = {c: np.empty(n) for c in TRACE_COLUMNS}
    i, t_end = 0, 0.0
    for s_idx, seg in enumerate(segments):
        ekf.start_segment()
        dt0 = float(np.median(np.diff(seg.t))) if len(seg.t) > 1 else 0.01
        shift = (t_end + dt0 - seg.t[0]) if s_idx else -seg.t[0]
        sw = steering_angle(seg, ekf.cfg.k_tbar)
        for j in range(len(seg.t)):
            t = float(seg.t[j]) + shift
            out = ekf.step(t, float(sw[j]), float(seg.v[j]), float(seg.r[j]), float(seg.a_y[j]))
            std = ekf.std
            k = float(ekf.x[K])
            cols["t"][i], cols["segment"][i] = t, s_idx
            cols["k"][i], cols["i_s"][i], cols["delta_off"][i] = k, ekf.x[I_S], ekf.x[D_OFF]
            cols["Cf"][i], cols["Cr"][i] = k * ekf.prior.Cf0, k * ekf.prior.Cr0
            cols["std_k"][i], cols["std_i_s"][i], cols["std_delta_off"][i] = std[K], std[I_S], std[D_OFF]
            cols["gated"][i], cols["shape_learn"][i], cols["b_r"][i] = out.gated, out.shape_learn, ekf.b_r
            cols["r_pred"][i], cols["r_meas"][i] = out.r_pred, seg.r[j] - ekf.b_r
            i += 1
        t_end = cols["t"][i - 1]
    return NominalTrace(columns=cols, segment_names=[s.name for s in segments])


def steering_angle(seg: OnlineLog, k_tbar: float) -> np.ndarray:
    """Steering angle fed to the filter: measured, minus the torsion-bar twist when ``k_tbar > 0``.

    Args:
        seg: Segment.
        k_tbar: Torsion-bar stiffness in Nm/rad, 0 = no correction.

    Returns:
        Angle in rad, per sample (sample-wise, so still causal).

    Raises:
        ValueError: If a correction is asked for but the segment has no ``T_sens``.
    """
    if k_tbar <= 0:
        return seg.delta_sw
    if seg.T_sens is None:
        raise ValueError(f"{seg.name}: k_tbar is set but the log has no T_sens column")
    return seg.delta_sw - seg.T_sens / k_tbar


def summarise(trace: NominalTrace, prior: NominalPrior, config: NominalOnlineConfig) -> NominalSummary:
    """Final values, convergence times and the understeer gradient.

    Convergence here uses the filter's own uncertainty (no truth needed):
    the first time after which std / value (``k``, ``i_s``) or std
    (``delta_off``) stays below the config threshold until the end.

    Args:
        trace: Drive trace.
        prior: Prior used.
        config: Tuning (thresholds).

    Returns:
        The summary.
    """
    c = trace.columns
    final = {name: float(c[name][-1]) for name in ("k", "i_s", "delta_off", "Cf", "Cr")}
    std = {name: float(c[f"std_{name}"][-1]) for name in ("k", "i_s", "delta_off")}
    t_conv = {
        "k": settle_time(c["t"], c["std_k"] / np.abs(c["k"]) < config.conv_rel_std),
        "i_s": settle_time(c["t"], c["std_i_s"] / np.abs(c["i_s"]) < config.conv_rel_std),
        "delta_off": settle_time(c["t"], c["std_delta_off"] < config.conv_std_delta_off),
    }
    p = trace_params(prior, final["Cf"], final["Cr"], final["i_s"])
    p0 = trace_params(prior, prior.Cf0, prior.Cr0, prior.i_s0)
    return NominalSummary(
        final=final, std=std, t_converged=t_conv,
        K_us=understeer_gradient(p), K_us_prior=understeer_gradient(p0),
        learn_fraction=float(1.0 - np.mean(c["gated"])), b_r=float(c["b_r"][-1]),
    )


def settle_time(t: np.ndarray, ok: np.ndarray) -> float | None:
    """First time from which ``ok`` stays true to the end.

    Args:
        t: Time.
        ok: Condition per sample.

    Returns:
        That time, or None if the condition is false at the last sample.
    """
    if len(ok) == 0 or not ok[-1]:
        return None
    bad = np.flatnonzero(~ok)
    return float(t[0] if len(bad) == 0 else t[bad[-1] + 1])


def trace_params(prior: NominalPrior, Cf: float, Cr: float, i_s: float):
    """Bicycle parameters from the prior's fixed values and the given stiffnesses."""
    from ...nominal.bicycle import BicycleParams

    return BicycleParams(m=prior.m, Iz=prior.Iz, lf=prior.lf, lr=prior.lr, Cf=Cf, Cr=Cr, steering_ratio=i_s)
