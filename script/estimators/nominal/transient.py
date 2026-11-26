"""ISO 7401 step-steer / sine sweep: fits Cf0, Cr0 (and Iz when not measured) to the bicycle model.

Nonlinear least squares on the measured ``r`` and ``a_y``. Constant offsets
for the yaw-rate and ``a_y`` biases are fitted alongside the parameters.
"""

from dataclasses import dataclass

import numpy as np
from scipy.optimize import least_squares

from .bicycle import BicycleParams, simulate
from .inputs import EgoLog, MeasuredParams

# Order of the entries of theta; "Iz" is only present when it is not measured.
THETA_NAMES: tuple[str, ...] = ("Cf0", "Cr0", "b_r", "b_ay", "Iz")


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


# Main computation function, it calculate Cf0, Cr0 (and Iz when not measured)
# by least-squares fitting the bicycle model to step-steer / sine-sweep logs
def fit_transient(logs: list[EgoLog], measured: MeasuredParams) -> TransientResult:
    """Fits the bicycle model to all given step-steer and sine-sweep logs together.

    Args:
        logs: Cleaned step-steer and / or sine-sweep logs (at least one).
        measured: Measured parameters, held fixed.

    Returns:
        Fitted parameters, their uncertainty and the residuals.

    Raises:
        ValueError: If no log is given, or the fit does not converge.
    """
    if not logs:
        raise ValueError("transient fit needs at least one step-steer or sine-sweep log")
    x0 = _initial_guess(measured)
    n = len(x0)
    lower = np.array([1.0, 1.0, -np.inf, -np.inf, 1.0][:n])
    # Offsets start at 0, so give them a physical scale instead of |x0|.
    x_scale = np.array([x0[0], x0[1], 0.01, 0.1, x0[-1]][:n])
    fit = least_squares(
        _residuals, x0, args=(logs, measured), bounds=(lower, np.inf), x_scale=x_scale, method="trf"
    )
    if not fit.success:
        raise ValueError(f"transient fit did not converge: {fit.message}")

    params, offsets = _unpack(fit.x, measured)
    std_all = _uncertainty(fit.jac, fit.fun)
    std = {name: float(std_all[i]) for i, name in enumerate(THETA_NAMES[:n]) if not name.startswith("b_")}

    err_r = np.concatenate([log.r - (simulate(params, log).r + offsets["b_r"]) for log in logs])
    err_ay = np.concatenate([log.a_y - (simulate(params, log).a_y + offsets["b_ay"]) for log in logs])
    return TransientResult(
        Cf0=params.Cf,
        Cr0=params.Cr,
        Iz=params.Iz,
        Iz_estimated=measured.Iz is None,
        std=std,
        residual_rms={"r": float(np.sqrt(np.mean(err_r**2))), "a_y": float(np.sqrt(np.mean(err_ay**2)))},
        offsets=offsets,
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
    params, offsets = _unpack(theta, measured)
    r_scale = max(float(np.std(np.concatenate([log.r for log in logs]))), 1e-6)
    ay_scale = max(float(np.std(np.concatenate([log.a_y for log in logs]))), 1e-6)
    parts = []
    for log in logs:
        pred = simulate(params, log)
        parts.append((log.r - (pred.r + offsets["b_r"])) / r_scale)
        parts.append((log.a_y - (pred.a_y + offsets["b_ay"])) / ay_scale)
    return np.concatenate(parts)


def _unpack(theta: np.ndarray, measured: MeasuredParams) -> tuple[BicycleParams, dict[str, float]]:
    """Splits the unknown vector into model parameters and offsets.

    ``theta = [Cf, Cr, b_r, b_ay]``, plus ``Iz`` at the end when it is not measured.

    Args:
        theta: Unknowns.
        measured: Measured parameters (fill the fixed fields).

    Returns:
        Bicycle parameters and the offsets ``{"b_r", "b_ay"}``.
    """
    Iz = float(theta[4]) if measured.Iz is None else measured.Iz
    params = BicycleParams(
        m=measured.m, Iz=Iz, lf=measured.lf, lr=measured.lr,
        Cf=float(theta[0]), Cr=float(theta[1]), steering_ratio=measured.steering_ratio,
    )
    return params, {"b_r": float(theta[2]), "b_ay": float(theta[3])}


def _initial_guess(measured: MeasuredParams) -> np.ndarray:
    """Starting point for the fit, from typical passenger-car values.

    Args:
        measured: Measured parameters (mass scales the stiffness guess).

    Returns:
        Initial ``theta``.
    """
    theta = [50.0 * measured.m, 50.0 * measured.m, 0.0, 0.0]
    if measured.Iz is None:
        theta.append(measured.m * measured.lf * measured.lr)
    return np.array(theta)


def _uncertainty(jacobian: np.ndarray, residuals: np.ndarray) -> np.ndarray:
    """Parameter standard deviations from the fit Jacobian.

    Args:
        jacobian: Jacobian of the residuals at the solution.
        residuals: Residuals at the solution.

    Returns:
        Standard deviation per entry of ``theta``.
    """
    n_res, n_par = jacobian.shape
    dof = max(n_res - n_par, 1)
    variance = float(residuals @ residuals) / dof
    cov = np.linalg.pinv(jacobian.T @ jacobian) * variance
    return np.sqrt(np.clip(np.diag(cov), 0.0, None))
