"""ISO 4138 circle: K_us from a_y vs delta, plus the FR-A6 steering ratio check.

Steady state: ``δ = L / R + K_us · a_y``. The intercept also absorbs a
constant ``a_y`` bias, so no bias removal is needed beforehand.
"""

from dataclasses import dataclass

import numpy as np

from .inputs import EgoLog, MeasuredParams

# FR-A6: warn when δ_sw / i_s and L / R differ by more than this fraction.
RATIO_TOLERANCE = 0.1

# Steady-state detection: signals are smoothed over this window before differentiating.
SMOOTH_WINDOW_S = 1.0
# Largest rates of change still counted as steady state.
MAX_DELTA_SW_RATE = 0.05  # rad/s at the steering wheel
MAX_V_RATE = 0.5  # m/s²
MAX_R_RATE = 0.02  # rad/s²
# Samples below this speed are never used.
MIN_SPEED = 2.0  # m/s
# Fewest steady-state samples a fit needs.
MIN_SAMPLES = 20
# FR-A6 uses the lowest-speed fraction of the steady samples.
LOW_SPEED_FRACTION = 0.2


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


# Main computation function, it calculate K_us, one of the (a) params
def fit_circle(log: EgoLog, measured: MeasuredParams) -> CircleResult:
    """Estimates ``K_us`` from a constant-radius circle log.

    Args:
        log: Cleaned circle log.
        measured: Measured parameters (``steering_ratio``, wheelbase).

    A right-hand circle (negative yaw rate) is mirrored, so ``K_us > 0``
    always means understeer.

    Returns:
        ``K_us`` with its fit quality and the FR-A6 check.

    Raises:
        ValueError: If the log has too few steady-state samples, or ``a_y``
            does not vary enough to fit a slope.
    """
    mask = _steady_state_mask(log)
    if mask.sum() < MIN_SAMPLES:
        raise ValueError(
            f"circle log: only {int(mask.sum())} steady-state samples, need at least {MIN_SAMPLES}"
        )
    sign = 1.0 if np.median(log.r[mask]) >= 0 else -1.0
    a_y = sign * log.a_y[mask]
    delta = sign * log.delta_sw[mask] / measured.steering_ratio
    if np.ptp(a_y) < 0.5:
        raise ValueError("circle log: steady-state a_y spans less than 0.5 m/s², cannot fit K_us")
    slope, intercept, slope_std, residual_rms = _fit_line(a_y, delta)
    return CircleResult(
        K_us=slope,
        K_us_std=slope_std,
        intercept=intercept,
        residual_rms=residual_rms,
        a_y=a_y,
        delta=delta,
        ratio_warning=check_steering_ratio(log, measured, mask),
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
    use = mask & (np.abs(log.r) > 1e-3)
    if use.sum() < MIN_SAMPLES:
        return None
    v_cut = np.quantile(log.v[use], LOW_SPEED_FRACTION)
    use &= log.v <= v_cut
    delta = np.median(np.abs(log.delta_sw[use])) / measured.steering_ratio
    geometric = np.median(np.abs(measured.wheelbase * log.r[use] / log.v[use]))
    diff = abs(delta - geometric) / geometric
    if diff <= RATIO_TOLERANCE:
        return None
    return (
        f"FR-A6: delta_sw / i_s = {delta:.4f} rad vs L / R = {geometric:.4f} rad "
        f"at v <= {v_cut:.1f} m/s ({diff:.0%} apart, tolerance {RATIO_TOLERANCE:.0%}); "
        f"check steering_ratio = {measured.steering_ratio:g}"
    )


def _steady_state_mask(log: EgoLog) -> np.ndarray:
    """Marks samples where steering, speed and yaw rate are nearly constant.

    Args:
        log: Cleaned circle log.

    Returns:
        Boolean array, True for steady-state samples.
    """
    dt = float(np.median(np.diff(log.t)))
    window = max(1, int(round(SMOOTH_WINDOW_S / dt)))

    def rate(x: np.ndarray) -> np.ndarray:
        smooth = np.convolve(x, np.ones(window) / window, mode="same")
        return np.abs(np.gradient(smooth, log.t))

    mask = (
        (rate(log.delta_sw) < MAX_DELTA_SW_RATE)
        & (rate(log.v) < MAX_V_RATE)
        & (rate(log.r) < MAX_R_RATE)
        & (log.v > MIN_SPEED)
    )
    # Edges of the moving average are biased toward zero: drop half a window each side.
    half = window // 2
    mask[:half] = False
    mask[len(mask) - half:] = False
    return mask


def _fit_line(x: np.ndarray, y: np.ndarray) -> tuple[float, float, float, float]:
    """Least-squares straight line ``y = slope · x + intercept``.

    Args:
        x: Input samples.
        y: Output samples.

    Returns:
        ``(slope, intercept, slope_std, residual_rms)``.
    """
    (slope, intercept), cov = np.polyfit(x, y, 1, cov=True)
    residual = y - (slope * x + intercept)
    return float(slope), float(intercept), float(np.sqrt(cov[0, 0])), float(np.sqrt(np.mean(residual**2)))
