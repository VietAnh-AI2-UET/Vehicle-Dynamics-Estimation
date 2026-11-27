"""Derives the ``_ref`` columns for scoring (docs/signal-mapping.md section 3).

Estimators never see these.
"""

import warnings

import numpy as np

from .reader import Table

# Below this forward speed (m/s), vy / vx is noise: beta_ref is NaN.
MIN_VX_FOR_BETA = 1.0

# What scoring may claim for each ref: "Reference", "Approximate reference".
REF_TIERS: dict[str, str] = {
    "vy_ref": "Reference",
    "beta_ref": "Reference",
    "r_ref": "Reference",
    "b_r_ref": "Reference",
    "bank_ref": "Approximate reference",
    "grade_ref": "Approximate reference",
    "ax_ref": "Approximate reference",
    "ay_ref": "Approximate reference",
    "b_ax_ref": "Approximate reference",
    "b_ay_ref": "Approximate reference",
}

# Only in simulator truth, never derived from gt. Tier "Reference".
TRUTH_ONLY: set[str] = {"Cf_m_ref", "Cr_m_ref", "K_us_ref", "T_driver_ref", "hands_on_ref",
                        "T_sens_ref", "T_EPS_ref", "T_aligning_ref", "driver_grip_ref", "override_ref"}


def _beta(gt: Table) -> np.ndarray:
    """``atan(gt_vy / gt_vx)``, NaN below ``MIN_VX_FOR_BETA``."""
    vx, vy = gt["gt_vx"], gt["gt_vy"]
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(np.abs(vx) >= MIN_VX_FOR_BETA, np.arctan(vy / vx), np.nan)


# One line per row of signal-mapping section 3: ref name → how to make it from (ego, gt).
_RECIPES = {
    "vy_ref": lambda ego, gt: gt["gt_vy"],
    "beta_ref": lambda ego, gt: _beta(gt),
    "r_ref": lambda ego, gt: gt["gt_yaw_rate"],
    "b_r_ref": lambda ego, gt: ego["r"] - gt["gt_yaw_rate"],
    "bank_ref": lambda ego, gt: gt["gt_roll"],
    "grade_ref": lambda ego, gt: gt["gt_pitch"],
    "ax_ref": lambda ego, gt: gt["gt_ax"],
    "ay_ref": lambda ego, gt: gt["gt_ay"],
    "b_ax_ref": lambda ego, gt: ego["a_x"] - gt["gt_ax"],
    "b_ay_ref": lambda ego, gt: ego["a_y"] - gt["gt_ay"],
}


def from_gt(ego: Table, gt: Table) -> Table:
    """Derives every ``REF_TIERS`` column from gt (and ego for the biases).

    A ref whose source column is missing is left out.

    Args:
        ego: Ego table on the grid.
        gt: Gt table on the same grid.

    Returns:
        ``t`` + ``_ref`` columns.
    """
    refs: Table = {"t": gt["t"]}
    for name, recipe in _RECIPES.items():
        try:
            refs[name] = recipe(ego, gt)
        except KeyError:
            pass
    return refs


def apply_truth(refs: Table, tiers: dict[str, str], truth: Table) -> tuple[Table, dict[str, str]]:
    """Replaces gt-derived refs with simulator truth, which counts as ``Reference``.

    Unknown truth columns are skipped with a warning (roadmap M12 row).

    Args:
        refs: Refs from ``from_gt`` (may be only ``t``).
        tiers: Tier per ref column.
        truth: Simulator truth table on the same grid.

    Returns:
        Updated refs and tiers.
    """
    refs, tiers = dict(refs), dict(tiers)
    for name, values in truth.items():
        if name == "t":
            continue
        if name in REF_TIERS or name in TRUTH_ONLY:
            refs[name], tiers[name] = values, "Reference"
        else:
            warnings.warn(f"unknown simulator truth column {name!r}, skipped")
    return refs, tiers
