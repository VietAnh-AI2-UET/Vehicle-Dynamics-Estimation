"""Rows of the parameter tables: estimate, reference, error %, tier, status. Pure."""

import numpy as np

from script.estimators.online.EPS.run import EpsOnlineResult
from script.estimators.online.nominal.run import NominalOnlineResult


# Targets of the learned values in tab (a): (allowed error, absolute?).
# k: PRD's ≤ 10 % on Cf0, Cr0 (Cf = k·Cf0, so k's error is Cf's error).
# i_s, delta_off: no PRD target; proposed = the ±5 % settle band of the online evaluation
# (delta_off: 5 % of its injected 0.03 rad offset = 0.0015 rad ≈ 0.09°).
ONLINE_A_TARGETS: dict[str, tuple[float, bool]] = {"k": (10.0, False), "i_s": (5.0, False), "delta_off": (0.0015, True)}

# Targets of the learned values in tab (d), error in %. No PRD target; proposed:
# K_lat ≤ 10 % (as the PRD's lumped (a) values), u_fr ≤ 30 % (friction from the cloud's
# thickness is rough; same width as the online sanity band).
ONLINE_D_TARGETS: dict[str, float] = {"K_lat": 10.0, "u_fr": 30.0}

# Output error target: RMS error ≤ this % of the gt amplitude.
OUTPUT_ERROR_TARGET = 5.0

# Table columns, in order.
COLUMNS: tuple[str, ...] = ("Parameter", "Reference", "Estimate", "Error %", "Target", "Tier", "Status")


def nominal_online_rows(result: NominalOnlineResult, reference: dict[str, float]) -> list[dict]:
    """Tab (a) table: fixed inputs (not scored), then the three learned values k, i_s, delta_off.

    Args:
        result: Result of ``online.nominal.run.identify``.
        reference: Reference parameters, may be empty.

    Returns:
        One dict per table row (keys = column names).
    """
    p, s = result.prior, result.summary
    rows = [_measured_row(name, value) for name, value in (("m", p.m), ("lf", p.lf), ("lr", p.lr))]
    rows.append(_measured_row(f"Iz ({p.Iz_source})", p.Iz))
    ref_cf = reference.get("Cf0", reference.get("Cf"))
    learned = (  # name, estimate, start, std, settle time, reference
        ("k", s.final["k"], 1.0, s.std["k"], s.t_converged["k"], ref_cf / p.Cf0 if ref_cf else None),
        ("i_s", s.final["i_s"], p.i_s0, s.std["i_s"], s.t_converged["i_s"], reference.get("steering_ratio")),
        ("delta_off (rad)", s.final["delta_off"], 0.0, s.std["delta_off"], s.t_converged["delta_off"],
         reference.get("delta_off")),
    )
    rows += [_learned_row(name, est, start, std, t_set, ref, *ONLINE_A_TARGETS[name.split()[0]])
             for name, est, start, std, t_set, ref in learned]
    return rows


def eps_online_rows(result: EpsOnlineResult, reference: tuple[float, float, int] | None = None) -> list[dict]:
    """Tab (d) table: the two learned values with reference, error, target and status.

    Args:
        result: Result of ``online.EPS.run.identify``.
        reference: ``(K_lat, u_fr, n_points)`` from ``evaluate.scoring.eps_reference``, or None.

    Returns:
        One dict per table row. The ISO prior is shown as the start value.
    """
    c = result.trace.columns
    ref_k, ref_fr = (reference[0], reference[1]) if reference else (None, None)
    settled = f"first fit {result.t_first_fit:.0f} s" if result.t_first_fit is not None else "no fit yet"
    rows = []
    for name, key, value, start, ref in (("K_lat (m/s² per u)", "K_lat", c["K_lat"][-1], result.prior.K_lat0, ref_k),
                                         ("u_fr", "u_fr", c["u_fr"][-1], result.prior.u_fr0, ref_fr)):
        target = ONLINE_D_TARGETS[key]
        out = {"Parameter": name, "Reference": f"prior {_fmt(start)}", "Estimate": f"{_fmt(value)} ({settled})",
               "Error %": "—", "Target": f"≤ {target:g} %", "Tier": "No reference", "Status": ""}
        if ref is not None:
            out |= {"Reference": f"{_fmt(ref)} (prior {_fmt(start)})", "Tier": "Reference"}
            if np.isfinite(value):  # no fit yet and no prior → nothing to score
                err = abs(value - ref) / abs(ref) * 100
                out |= {"Error %": _fmt(err, ".1f"), "Status": "Pass" if err <= target else "Fail"}
        rows.append(out)
    return rows


def _learned_row(name: str, value: float, start: float, std: float, t_settled: float | None,
                 reference: float | None, target: float, absolute: bool) -> dict:
    """One learned value: estimate ± std (settle time), reference, error, target, Pass/Fail.

    Args:
        name: Row label.
        value: Final estimate.
        start: Start value of the filter.
        std: Final standard deviation.
        t_settled: Time from which the filter's own uncertainty stayed small, or None.
        reference: True value, or None (then no error, no status).
        target: Allowed error: % of the reference, or an absolute value when ``absolute``.
        absolute: Error in the value's unit (for a true value of 0, where % has no meaning).
    """
    settled = f"settled {t_settled:.0f} s" if t_settled is not None else "not settled"
    target_text = f"≤ {_fmt(target)}" if absolute else f"≤ {target:g} %"
    out = {"Parameter": name, "Reference": f"start {_fmt(start)}",
           "Estimate": f"{_fmt(value)} ± {_fmt(std, '.2g')} ({settled})", "Error %": "—",
           "Target": target_text, "Tier": "No reference", "Status": ""}
    if reference is None:
        return out
    err = abs(value - reference) if absolute else abs(value - reference) / abs(reference) * 100
    return out | {"Reference": f"{_fmt(reference)} (start {_fmt(start)})", "Tier": "Reference",
                  "Error %": _fmt(err, ".2g") + " (abs)" if absolute else _fmt(err, ".1f"),
                  "Status": "Pass" if err <= target else "Fail"}


def row(name: str, estimate: float | None, reference: float | None, target: float | None) -> dict:
    """One table row. No reference → "No reference", no status.

    Args:
        name: Parameter name.
        estimate: Estimated value, or None.
        reference: Reference value, or None.
        target: Target error in %, or None.

    Returns:
        ``Parameter, Reference, Estimate, Error %, Target, Tier, Status``.
    """
    error = None
    if estimate is not None and reference:
        error = abs(estimate - reference) / abs(reference) * 100
    status = ""
    if error is not None and target is not None:
        status = "Pass" if error <= target else "Fail"
    return {
        "Parameter": name,
        "Reference": _fmt(reference),
        "Estimate": _fmt(estimate),
        "Error %": _fmt(error, ".1f"),
        "Target": f"≤ {target:g} %" if target is not None else "Not set",
        "Tier": "Reference" if reference is not None else "No reference",
        "Status": status,
    }


def output_error_row(label: str, predicted: np.ndarray, gt: np.ndarray | None) -> dict:
    """One row for the output error of one signal (``≤ 5 %`` of amplitude).

    Args:
        label: e.g. ``"r predicted vs gt"``.
        predicted: Model output.
        gt: gt values on the same grid, or None.

    Returns:
        A row with the same columns as ``row``.
    """
    error = output_error_pct(predicted, gt) if gt is not None else None
    status = "" if error is None or np.isnan(error) else ("Pass" if error <= OUTPUT_ERROR_TARGET else "Fail")
    return {
        "Parameter": label, "Reference": "gt" if gt is not None else "—", "Estimate": "—",
        "Error %": _fmt(error, ".1f"), "Target": f"≤ {OUTPUT_ERROR_TARGET:g} % of amplitude",
        "Tier": "Reference" if gt is not None else "No reference", "Status": status,
    }


def output_error_pct(predicted: np.ndarray, gt: np.ndarray) -> float:
    """RMS error as % of the gt amplitude (PRD: ≤ 5 % of amplitude).

    Args:
        predicted: Model output.
        gt: gt values on the same grid.

    Returns:
        Error in %, ignoring NaN samples. NaN when gt is flat or empty.
    """
    ok = ~np.isnan(predicted) & ~np.isnan(gt)
    if not ok.any():
        return float("nan")
    amplitude = (np.max(gt[ok]) - np.min(gt[ok])) / 2
    if amplitude == 0:
        return float("nan")
    return float(np.sqrt(np.mean((predicted[ok] - gt[ok]) ** 2)) / amplitude * 100)


def _measured_row(name: str, value: float) -> dict:
    """A measured parameter: a known input, shown under Reference, never scored."""
    return {"Parameter": name, "Reference": _fmt(value), "Estimate": "—", "Error %": "—",
            "Target": "—", "Tier": "Measured", "Status": ""}


def _fmt(value: float | None, spec: str = ".4g") -> str:
    """Number → text, None or NaN → "—"."""
    if value is None or np.isnan(value):
        return "—"
    return format(value, spec)


def metric_row(name: str, value: float | None, target_text: str, target: float | None,
               tier: str | None) -> dict:
    """A row for an error metric (RMSE, final error), not a parameter.

    Only ``Reference`` rows get Pass / Fail (FR-U3).

    Args:
        name: e.g. ``"β RMSE (°)"``.
        value: The error, or None when there is no reference.
        target_text: Shown in the Target column.
        target: Pass threshold, or None.
        tier: Tier of the reference column, or None when there is none.

    Returns:
        A row with the same columns as ``row``.
    """
    tier = tier or "No reference"
    status = ""
    if tier == "Reference" and value is not None and target is not None:
        status = "Pass" if value <= target else "Fail"
    return {"Parameter": name, "Reference": "—" if tier == "No reference" else "yes", "Estimate": _fmt(value),
            "Error %": "—", "Target": target_text, "Tier": tier, "Status": status}


def not_estimated_row(name: str) -> dict:
    """A PRD output the online pipeline does not estimate yet."""
    return {"Parameter": name, "Reference": "—", "Estimate": "Not estimated", "Error %": "—",
            "Target": "—", "Tier": "—", "Status": ""}


def info_row(name: str, text: str) -> dict:
    """A count or share shown as text, never scored."""
    return {"Parameter": name, "Reference": "—", "Estimate": text, "Error %": "—",
            "Target": "—", "Tier": "Info", "Status": ""}
