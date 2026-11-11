"""ISO 7401 step-steer / sine sweep: fits Cf0, Cr0 (and Iz when not measured) to the bicycle model.

Nonlinear least squares on the measured ``r`` and ``a_y``. Constant offsets
for the yaw-rate and ``a_y`` biases are fitted alongside the parameters.
"""

from dataclasses import dataclass

import numpy as np

from .bicycle import BicycleParams
from .inputs import EgoLog, MeasuredParams


@dataclass
class TransientResult:
    """Result of the transient fit (FR-A2, FR-A3, FR-A4).

    Attributes:
        Cf0: Front cornering stiffness in N/rad.
        Cr0: Rear cornering stiffness in N/rad.
        Iz: Yaw inertia in kg·m² (measured value passed through, or estimated).
        Iz_estimated: True when ``Iz`` was estimated here.
        std: Standard deviation per estimated parameter, keyed by name.
        residual_rms: RMS residual per signal, keys ``"r"`` and ``"a_y"``.
        offsets: Fitted constant offsets, keys ``"b_r"`` (rad/s) and ``"b_ay"`` (m/s²).
    """

    Cf0: float
    Cr0: float
    Iz: float
    Iz_estimated: bool
    std: dict[str, float]
    residual_rms: dict[str, float]
    offsets: dict[str, float]


def fit_transient(logs: list[EgoLog], measured: MeasuredParams) -> TransientResult:
    """Fits the bicycle model to all given step-steer and sine-sweep logs together.

    Args:
        logs: Cleaned step-steer and / or sine-sweep logs (at least one).
        measured: Measured parameters, held fixed.

    Returns:
        Fitted parameters, their uncertainty and the residuals.
    """
    # TODO: scipy.optimize.least_squares(_residuals, _initial_guess(measured)); _uncertainty
    return TransientResult(
        Cf0=0.0, Cr0=0.0, Iz=0.0, Iz_estimated=measured.Iz is None,
        std={}, residual_rms={}, offsets={},
    )


def _residuals(theta: np.ndarray, logs: list[EgoLog], measured: MeasuredParams) -> np.ndarray:
    """Stacked, normalised residuals of ``r`` and ``a_y`` over all logs.

    Args:
        theta: Unknowns, see ``_unpack``.
        logs: Logs being fitted.
        measured: Measured parameters.

    Returns:
        1-D residual vector (measured − (predicted + offset)), each signal scaled by its spread.
    """
    # TODO: params, offsets = _unpack; bicycle.simulate per log; stack residuals
    return np.zeros(0)


def _unpack(theta: np.ndarray, measured: MeasuredParams) -> tuple[BicycleParams, dict[str, float]]:
    """Splits the unknown vector into model parameters and offsets.

    ``theta = [Cf, Cr, b_r, b_ay]``, plus ``Iz`` at the end when it is not measured.

    Args:
        theta: Unknowns.
        measured: Measured parameters (fill the fixed fields).

    Returns:
        Bicycle parameters and the offsets ``{"b_r", "b_ay"}``.
    """
    # TODO: build BicycleParams from measured + theta
    params = BicycleParams(
        m=measured.m, Iz=measured.Iz or 0.0, lf=measured.lf, lr=measured.lr,
        Cf=0.0, Cr=0.0, steering_ratio=measured.steering_ratio,
    )
    return params, {}


def _initial_guess(measured: MeasuredParams) -> np.ndarray:
    """Starting point for the fit, from typical passenger-car values.

    Args:
        measured: Measured parameters (mass scales the stiffness guess).

    Returns:
        Initial ``theta``.
    """
    # TODO: Cf, Cr ≈ 50·m N/rad, offsets 0, Iz ≈ m·lf·lr if not measured
    return np.zeros(0)


def _uncertainty(jacobian: np.ndarray, residuals: np.ndarray) -> np.ndarray:
    """Parameter standard deviations from the fit Jacobian.

    Args:
        jacobian: Jacobian of the residuals at the solution.
        residuals: Residuals at the solution.

    Returns:
        Standard deviation per entry of ``theta``.
    """
    # TODO: sqrt(diag(inv(JᵀJ)) · residual variance)
    return np.zeros(0)
