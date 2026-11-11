"""ISO 4138 circle: K_us from a_y vs delta, plus the FR-A6 steering ratio check.

Steady state: ``δ = L / R + K_us · a_y``. The intercept also absorbs a
constant ``a_y`` bias, so no bias removal is needed beforehand.
"""

from dataclasses import dataclass

import numpy as np

from .inputs import EgoLog, MeasuredParams

# FR-A6: warn when δ_sw / i_s and L / R differ by more than this fraction.
RATIO_TOLERANCE = 0.1


@dataclass
class CircleResult:
    """Result of the circle fit (FR-A1, FR-A4, FR-A6).

    Attributes:
        K_us: Understeer gradient in rad/(m/s²).
        K_us_std: Standard deviation of ``K_us`` from the fit.
        intercept: Fitted intercept in rad (``L / R`` + bias effect).
        residual_rms: RMS of the fit residual in rad.
        a_y: Steady-state ``a_y`` samples used in the fit, m/s² (for the plot).
        delta: Matching road wheel angles in rad (for the plot).
        ratio_warning: FR-A6 warning text, or None when within tolerance.
    """

    K_us: float
    K_us_std: float
    intercept: float
    residual_rms: float
    a_y: np.ndarray
    delta: np.ndarray
    ratio_warning: str | None


def fit_circle(log: EgoLog, measured: MeasuredParams) -> CircleResult:
    """Estimates ``K_us`` from a constant-radius circle log.

    Args:
        log: Cleaned circle log.
        measured: Measured parameters (``steering_ratio``, wheelbase).

    Returns:
        ``K_us`` with its fit quality and the FR-A6 check.
    """
    # TODO: mask = _steady_state_mask; delta = delta_sw / i_s; _fit_line(a_y, delta); check_steering_ratio
    return CircleResult(
        K_us=0.0, K_us_std=0.0, intercept=0.0, residual_rms=0.0,
        a_y=log.a_y, delta=log.delta_sw, ratio_warning=None,
    )


def check_steering_ratio(log: EgoLog, measured: MeasuredParams, mask: np.ndarray) -> str | None:
    """FR-A6: compares ``δ_sw / i_s`` with ``L / R`` (``R = v / r``) at low speed.

    Only warns; the measured ``steering_ratio`` is never changed.

    Args:
        log: Cleaned circle log.
        measured: Measured parameters.
        mask: Steady-state samples to use.

    Returns:
        A warning text when the difference is above ``RATIO_TOLERANCE``, else None.
    """
    # TODO: use the lowest-speed steady samples, compare the two angles
    return None


def _steady_state_mask(log: EgoLog) -> np.ndarray:
    """Marks samples where steering, speed and yaw rate are nearly constant.

    Args:
        log: Cleaned circle log.

    Returns:
        Boolean array, True for steady-state samples.
    """
    # TODO: low |d(delta_sw)/dt| and |dv/dt|, v above a minimum speed
    return np.ones_like(log.t, dtype=bool)


def _fit_line(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float, float]:
    """Least-squares straight line ``y = slope · x + intercept``.

    Args:
        x: Input samples.
        y: Output samples.

    Returns:
        ``(slope, intercept, slope_std, residual_rms)``.
    """
    # TODO: np.polyfit with cov=True
    return 0.0, 0.0, 0.0, 0.0
