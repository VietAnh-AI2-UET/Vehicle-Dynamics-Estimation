"""Fits the column parameters to all logs together (FR-D1, FR-D2)."""

from dataclasses import dataclass, field

import numpy as np
from scipy.optimize import least_squares

from .column import ColumnParams, simulate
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


# Main computation function, it calculates J_c, B_c, k_tb, T_fric and tau_d, five of the (d) params
def fit_column(logs: list[EpsLog], input_signal: str) -> ColumnFit:
    """Finds the column parameters that make ``column.simulate`` reproduce the measured angle.

    Args:
        logs: Every log given.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        Fitted parameters, std and residuals.
    """
    x0 = _initial_guess()
    lower = [1e-4, 0.0, 0.0, 0.0, 0.0]
    upper = [1.0, 10.0, 100.0, 20.0, 0.3]
    sol = least_squares(_residuals, x0, bounds=(lower, upper), x_scale=x0, args=(logs, input_signal))

    # Parameter std from the Jacobian: cov = s² · (JᵀJ)⁻¹
    dof = max(len(sol.fun) - len(x0), 1)
    cov = np.linalg.pinv(sol.jac.T @ sol.jac) * (sol.fun @ sol.fun) / dof
    params = ColumnParams(*sol.x)
    return ColumnFit(
        params=params,
        std={name: float(np.sqrt(max(cov[i, i], 0.0))) for i, name in enumerate(THETA_NAMES)},
        residual_rms={
            log.name: float(np.sqrt(np.mean((simulate(params, log, input_signal).delta_sw - log.delta_sw) ** 2)))
            for log in logs
        },
    )


def _residuals(theta: np.ndarray, logs: list[EpsLog], input_signal: str) -> np.ndarray:
    """Stacked angle residuals of all logs; the least-squares cost.

    Args:
        theta: Unknowns in ``THETA_NAMES`` order.
        logs: Every log given.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        Predicted minus measured ``delta_sw``, all logs end to end.
    """
    params = ColumnParams(*theta)
    return np.concatenate([simulate(params, log, input_signal).delta_sw - log.delta_sw for log in logs])


def _initial_guess() -> np.ndarray:
    """Starting values from typical passenger-car columns.

    Returns:
        Unknowns in ``THETA_NAMES`` order.
    """
    return np.array([0.05, 0.5, 2.0, 1.0, 0.02])
