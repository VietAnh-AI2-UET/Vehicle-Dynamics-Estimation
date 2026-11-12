"""Fits the column parameters to all logs together (FR-D1, FR-D2)."""

from dataclasses import dataclass, field

import numpy as np

from .column import ColumnParams
from .inputs import EpsLog

# Order of the unknowns in the least-squares vector.
THETA_NAMES: tuple[str, ...] = ("J_c", "B_c", "k_tb", "T_fric", "tau_d")


@dataclass
class ColumnFit:
    """Result of the column fit.

    Attributes:
        params: Fitted column parameters.
        std: Std per parameter, keyed by ``THETA_NAMES``.
        residual_rms: Angle residual RMS per log in rad, keyed by manoeuvre name.
    """

    params: ColumnParams
    std: dict[str, float] = field(default_factory=dict)
    residual_rms: dict[str, float] = field(default_factory=dict)


def fit_column(logs: list[EpsLog], input_signal: str) -> ColumnFit:
    """Finds the column parameters that make ``column.simulate`` reproduce the measured angle.

    Args:
        logs: Every log given.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        Fitted parameters, std and residuals.
    """
    # TODO: scipy least_squares over _residuals, start from _initial_guess
    raise NotImplementedError


def _residuals(theta: np.ndarray, logs: list[EpsLog], input_signal: str) -> np.ndarray:
    """Stacked angle residuals of all logs; the least-squares cost.

    Args:
        theta: Unknowns in ``THETA_NAMES`` order.
        logs: Every log given.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        Predicted minus measured ``delta_sw``, all logs end to end.
    """
    # TODO: simulate each log, subtract measured angle, concatenate
    raise NotImplementedError


def _initial_guess() -> np.ndarray:
    """Starting values from typical passenger-car columns.

    Returns:
        Unknowns in ``THETA_NAMES`` order.
    """
    # TODO: typical J_c, B_c, k_tb, T_fric, tau_d
    raise NotImplementedError
