"""Puts every column on one 100 Hz grid and joins ego and gt on ``t``."""

import numpy as np

from .reader import Table
from .signals import BY_NAME, HOLD_UNITS, UNWRAP

DT_S = 0.01

# Slowest signal is 25 Hz (40 ms). A longer hole is a dropout and stays NaN.
MAX_GAP_S = 0.2

# Truth columns that are flags, so they hold like HOLD_UNITS signals.
HOLD_REFS: set[str] = {"hands_on_ref"}

# Two times closer than this are the same sample.
_EPS = 1e-9


def make_grid(t_start: float, t_end: float) -> np.ndarray:
    """10 ms grid from ``t_start`` to ``t_end``.

    Args:
        t_start: First time in s.
        t_end: Last time in s.

    Returns:
        Grid times in s, multiples of ``DT_S``.
    """
    k0 = int(np.ceil(t_start / DT_S - _EPS))
    k1 = int(np.floor(t_end / DT_S + _EPS))
    return np.arange(k0, k1 + 1) * DT_S


def common_grid(ego: Table, gt: Table | None) -> np.ndarray:
    """Grid over the time both logs cover (the join on ``t``).

    Args:
        ego: SI ego table.
        gt: SI gt table, or None.

    Returns:
        The grid. Ego range only when there is no gt.

    Raises:
        ValueError: If ego and gt do not overlap in time.
    """
    start, end = np.nanmin(ego["t"]), np.nanmax(ego["t"])
    if gt is not None:
        start, end = max(start, np.nanmin(gt["t"])), min(end, np.nanmax(gt["t"]))
    if end < start:
        raise ValueError("ego and gt logs do not overlap in time")
    return make_grid(start, end)


def to_grid(table: Table, grid: np.ndarray) -> Table:
    """Resamples every column of a table onto the grid.

    Linear by default; ``HOLD_UNITS`` hold; ``UNWRAP`` columns unwrap first.
    Grid points inside a gap longer than ``MAX_GAP_S`` are NaN.

    Args:
        table: SI table on its own time stamps.
        grid: Target grid.

    Returns:
        Same columns on ``grid``; ``t`` is the grid.
    """
    out: Table = {"t": grid}
    for name, values in table.items():
        if name == "t":
            continue
        ok = ~np.isnan(values) & ~np.isnan(table["t"])
        ts, xs = table["t"][ok], values[ok]
        if len(ts) == 0:
            out[name] = np.full(len(grid), np.nan)
            continue
        hold = name in HOLD_REFS or (name in BY_NAME and BY_NAME[name].unit in HOLD_UNITS)
        if hold:
            idx = np.clip(np.searchsorted(ts, grid + _EPS, side="right") - 1, 0, len(ts) - 1)
            resampled = xs[idx]
        else:
            if name in UNWRAP:
                xs = np.unwrap(xs)
            resampled = np.interp(grid, ts, xs)
        resampled[_gap_mask(ts, grid)] = np.nan
        out[name] = resampled
    return out


def _gap_mask(t_samples: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Marks grid points that fall inside a gap longer than ``MAX_GAP_S``.

    Before the first or after the last sample counts as a gap from that sample.

    Args:
        t_samples: Times of the real samples of one column.
        grid: Target grid.

    Returns:
        True where the grid point must be NaN.
    """
    n = len(t_samples)
    i = np.searchsorted(t_samples, grid - _EPS)  # first sample at or after the grid point
    nxt = np.where(i < n, t_samples[np.minimum(i, n - 1)], np.inf)
    prev = np.where(i > 0, t_samples[np.maximum(i - 1, 0)], -np.inf)
    on_sample = np.abs(nxt - grid) <= _EPS
    gap = np.where(i == 0, nxt - grid, np.where(i == n, grid - prev, nxt - prev))
    return ~on_sample & (gap > MAX_GAP_S)
