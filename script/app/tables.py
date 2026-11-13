"""Rows of the parameter tables: estimate, reference, error %, tier, status. Pure."""

from dataclasses import asdict

import numpy as np

from script.estimators.EPS.run import EpsResult
from script.estimators.nominal.run import NominalResult

# Target error in % per parameter (PRD section 5). None = not set.
NOMINAL_TARGETS: dict[str, float | None] = {"Cf0": 10, "Cr0": 10, "K_us": 10, "Iz": 5}
EPS_TARGETS: dict[str, float | None] = {
    "J_c": None, "B_c": None, "k_tb": None, "T_fric": 10, "tau_d": 10, "f_bw": 10, "delta_rate": None,
}

# Output error target: RMS error ≤ this % of the gt amplitude.
OUTPUT_ERROR_TARGET = 5.0

# Table columns, in order.
COLUMNS: tuple[str, ...] = ("Parameter", "Reference", "Estimate", "Error %", "Target", "Tier", "Status")


def nominal_rows(result: NominalResult, reference: dict[str, float]) -> list[dict]:
    """Tab (a) table: measured rows (not scored), then estimated rows.

    Args:
        result: Result of ``nominal.run.identify``.
        reference: Reference parameters, may be empty.

    Returns:
        One dict per table row (keys = column names).
    """
    measured = ["m", "lf", "lr", "steering_ratio"] + (["Iz"] if result.nominal.Iz_measured else [])
    rows = [_measured_row(name, getattr(result.measured, name)) for name in measured]
    for name, target in NOMINAL_TARGETS.items():
        if name == "Iz" and result.nominal.Iz_measured:
            continue
        rows.append(row(name, getattr(result.nominal, name), reference.get(name), target))
    return rows


def eps_rows(result: EpsResult, reference: dict[str, float]) -> list[dict]:
    """Tab (d) table: one row per EPS parameter.

    Args:
        result: Result of ``EPS.run.identify``.
        reference: Reference parameters, may be empty.

    Returns:
        One dict per table row.
    """
    estimates = asdict(result.column.params) | asdict(result.limits)
    return [row(name, estimates[name], reference.get(name), target) for name, target in EPS_TARGETS.items()]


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
    """A measured parameter: shown, never scored."""
    return {"Parameter": name, "Reference": "—", "Estimate": _fmt(value), "Error %": "—",
            "Target": "—", "Tier": "Measured", "Status": ""}


def _fmt(value: float | None, spec: str = ".4g") -> str:
    """Number → text, None or NaN → "—"."""
    if value is None or np.isnan(value):
        return "—"
    return format(value, spec)
