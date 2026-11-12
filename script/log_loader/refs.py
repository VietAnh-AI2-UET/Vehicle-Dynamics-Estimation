"""Derives the ``_ref`` columns for scoring (docs/signal-mapping.md section 3).

Estimators never see these.
"""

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
TRUTH_ONLY: set[str] = {"Cf_m_ref", "Cr_m_ref", "K_us_ref", "T_driver_ref", "hands_on_ref"}


def from_gt(ego: Table, gt: Table) -> Table:
    """Derives every ``REF_TIERS`` column from gt (and ego for the biases).

    Args:
        ego: Ego table on the grid.
        gt: Gt table on the same grid.

    Returns:
        ``t`` + ``_ref`` columns.
    """
    # TODO: one line per row of signal-mapping section 3
    raise NotImplementedError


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
    # TODO: copy known columns, tier "Reference", warn on unknown
    raise NotImplementedError
