"""Total Least Squares line fit: both axes are noisy, so fit the line closest to the points perpendicularly."""

from dataclasses import dataclass

import numpy as np


@dataclass
class LineFit:
    """A fitted line ``u = slope · a_lat + intercept``.

    Attributes:
        slope: du/da_lat in 1/(m/s²).
        intercept: u at zero lateral acceleration.
        spread_u: Std of the points around the line, measured along u
            (perpendicular std converted to u units).
        n: Number of points.
    """

    slope: float
    intercept: float
    spread_u: float
    n: int


def fit_line(a_lat: np.ndarray, u: np.ndarray, u_scale: float = 1.0) -> LineFit | None:
    """Fits ``u`` against ``a_lat`` by TLS.

    Centre the cloud, take its main direction (largest singular vector);
    the line runs through the centre along it. ``u`` is scaled by ``u_scale``
    before the fit so both axes carry similar noise.

    Args:
        a_lat: Lateral acceleration in m/s².
        u: Normalised torque.
        u_scale: Factor applied to ``u`` before fitting.

    Returns:
        The line, or None with fewer than 2 points or a vertical line.
    """
    a_lat, u = np.asarray(a_lat, dtype=float), np.asarray(u, dtype=float) * u_scale
    if len(a_lat) < 2:
        return None
    ca, cu = a_lat.mean(), u.mean()
    X = np.column_stack([a_lat - ca, u - cu])
    _, _, vt = np.linalg.svd(X, full_matrices=False)
    da, du = vt[0]
    if abs(da) < 1e-12:
        return None
    slope = du / da
    normal = vt[1]
    perp = X @ normal
    spread = float(np.std(perp)) * np.sqrt(1.0 + slope**2)  # perpendicular distance → distance along u
    return LineFit(
        slope=slope / u_scale, intercept=(cu - slope * ca) / u_scale, spread_u=spread / u_scale, n=len(a_lat)
    )


def lat_params(line: LineFit, friction_factor: float) -> tuple[float, float] | None:
    """Turns a line into the controller values.

    Args:
        line: TLS line of u against a_lat.
        friction_factor: u_fr = factor × spread.

    Returns:
        ``(K_lat, u_fr)``: lateral acceleration per unit u in m/s², and friction in u.
        None when the slope is zero.
    """
    if abs(line.slope) < 1e-12:
        return None
    return 1.0 / line.slope, friction_factor * line.spread_u


def control_u(a_lat_des: np.ndarray, K_lat: float, u_fr: float) -> np.ndarray:
    """Feed-forward law used to check the result: ``u = a_lat_des / K_lat + u_fr · sign(a_lat_des)``."""
    a = np.asarray(a_lat_des, dtype=float)
    return a / K_lat + u_fr * np.sign(a)
