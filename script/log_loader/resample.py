"""Puts every column on one 100 Hz grid and joins ego and gt on ``t``."""

import numpy as np

from .reader import Table

DT_S = 0.01

# Slowest signal is 25 Hz (40 ms). A longer hole is a dropout and stays NaN.
MAX_GAP_S = 0.2


def make_grid(t_start: float, t_end: float) -> np.ndarray:
    """10 ms grid from ``t_start`` to ``t_end``.

    Args:
        t_start: First time in s.
        t_end: Last time in s.

    Returns:
        Grid times in s, multiples of ``DT_S``.
    """
    # TODO: round start up, end down, to DT_S
    raise NotImplementedError


def common_grid(ego: Table, gt: Table | None) -> np.ndarray:
    """Grid over the time both logs cover (the join on ``t``).

    Args:
        ego: SI ego table.
        gt: SI gt table, or None.

    Returns:
        The grid. Ego range only when there is no gt.
    """
    # TODO: overlap of the two t ranges → make_grid
    raise NotImplementedError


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
    # TODO: per column: drop NaN samples, pick method, mask long gaps
    raise NotImplementedError


def _gap_mask(t_samples: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Marks grid points that fall inside a gap longer than ``MAX_GAP_S``.

    Args:
        t_samples: Times of the real samples of one column.
        grid: Target grid.

    Returns:
        True where the grid point must be NaN.
    """
    # TODO: searchsorted, compare neighbour distance with MAX_GAP_S
    raise NotImplementedError
