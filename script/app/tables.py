"""Rows of the parameter tables: estimate, reference, error %, tier, status. Pure."""

import numpy as np

from script.estimators.online.EPS.run import EpsOnlineResult
from script.estimators.online.nominal.run import NominalOnlineResult

# Target error in % per parameter (PRD section 5). None = not set.
NOMINAL_TARGETS: dict[str, float | None] = {"Cf": 10, "Cr": 10, "K_us": 10}

# Output error target: RMS error ≤ this % of the gt amplitude.
OUTPUT_ERROR_TARGET = 5.0

# Table columns, in order.
COLUMNS: tuple[str, ...] = ("Parameter", "Reference", "Estimate", "Error %", "Target", "Tier", "Status")


def nominal_online_rows(result: NominalOnlineResult, reference: dict[str, float]) -> list[dict]:
    """Tab (a) table: fixed inputs (not scored), learned values, then values worked out from them.

    ``Cf``, ``Cr`` are scored against the reference ``Cf0``, ``Cr0``; ``K_us`` against ``K_us``.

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
    k_row = _learned_row("k", s.final["k"], 1.0, s.std["k"], s.t_converged["k"])
    if ref_cf:  # reference k = reference Cf0 / prior Cf0
        k_ref = ref_cf / p.Cf0
        k_row |= {"Reference": f"{_fmt(k_ref)} (start 1)", "Error %": _fmt(abs(s.final["k"] - k_ref) / k_ref * 100, ".1f"),
                  "Tier": "Reference"}
    rows += [k_row,
             _with_reference(_learned_row("i_s", s.final["i_s"], p.i_s0, s.std["i_s"], s.t_converged["i_s"]),
                             s.final["i_s"], reference.get("steering_ratio"), p.i_s0),
             _with_reference(_learned_row("delta_off (rad)", s.final["delta_off"], 0.0, s.std["delta_off"],
                                          s.t_converged["delta_off"]),
                             s.final["delta_off"], reference.get("delta_off"), 0.0, absolute=True)]
    estimates = {"Cf": s.final["Cf"], "Cr": s.final["Cr"], "K_us": s.K_us}
    refs = {"Cf": reference.get("Cf0", reference.get("Cf")), "Cr": reference.get("Cr0", reference.get("Cr")),
            "K_us": reference.get("K_us")}
    rows += [row(name, estimates[name], refs[name], target) for name, target in NOMINAL_TARGETS.items()]
    rows.append(_info_row("gyro offset removed (rad/s)", s.b_r))
    rows.append(_info_row("share of samples learning", s.learn_fraction))
    return rows


def eps_online_rows(result: EpsOnlineResult) -> list[dict]:
    """Tab (d) table: final online values next to the batch prior. No references exist for these.

    Args:
        result: Result of ``online.EPS.run.identify``.

    Returns:
        One dict per table row.
    """
    c = result.trace.columns
    rows = [
        row("K_lat (m/s² per u)", float(c["K_lat"][-1]), None, None) | {"Reference": _fmt(result.prior.K_lat0), "Tier": "ISO prior"},
        row("u_fr", float(c["u_fr"][-1]), None, None) | {"Reference": _fmt(result.prior.u_fr0), "Tier": "ISO prior"},
    ]
    rows.append(_info_row("first fit at (s)", result.t_first_fit))
    rows.append(_info_row("accepted samples", float(c["accepted"].sum())))
    rows.append(_info_row("torque input", None) | {"Estimate": result.input_signal})
    return rows


def _with_reference(r: dict, estimate: float, reference: float | None, start: float, absolute: bool = False) -> dict:
    """Adds a reference to a learned-value row. ``absolute``: error in the value's unit (a true 0 has no %)."""
    if reference is None:
        return r
    err = abs(estimate - reference)
    shown = _fmt(err, ".2g") if absolute else _fmt(err / abs(reference) * 100, ".1f")
    return r | {"Reference": f"{_fmt(reference)} (start {_fmt(start)})", "Tier": "Reference",
                "Error %": shown + (" (abs)" if absolute else "")}


def _learned_row(name: str, value: float, start: float, std: float, t_settled: float | None) -> dict:
    """A learned value with no reference: start value under Reference, std and settle time in Target."""
    settled = f"settled at {t_settled:.0f} s" if t_settled is not None else "not settled"
    return {"Parameter": name, "Reference": f"start {_fmt(start)}", "Estimate": _fmt(value),
            "Error %": "—", "Target": f"± {_fmt(std, '.2g')}, {settled}", "Tier": "No reference", "Status": ""}


def _info_row(name: str, value: float | None) -> dict:
    """A diagnostic number, not scored."""
    return {"Parameter": name, "Reference": "—", "Estimate": _fmt(value), "Error %": "—",
            "Target": "—", "Tier": "Info", "Status": ""}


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
