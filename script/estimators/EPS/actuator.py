"""Actuator limits read straight from the logs (FR-D3): bandwidth and rate limit.

``tau_d`` is the third FR-D3 output; it comes from the column fit, not from here.
"""

from dataclasses import dataclass

import numpy as np
from scipy.signal import coherence, csd, welch

from .inputs import EpsLog

# Bandwidth = frequency where angle/torque gain falls this far below its low-frequency value.
BANDWIDTH_DROP_DB = -3.0

# Frequency bins with coherence below this are noise and skipped.
MIN_COHERENCE = 0.8


@dataclass
class ActuatorLimits:
    """What a controller must not command beyond. None means no log could give it.

    Attributes:
        f_bw: Bandwidth in Hz. Needs the sine-sweep log.
        delta_rate: Largest steering wheel speed seen, in rad/s. Any log.
    """

    f_bw: float | None = None
    delta_rate: float | None = None


def measure_limits(sweep: EpsLog | None, logs: list[EpsLog], input_signal: str) -> ActuatorLimits:
    """Collects every limit the given logs can give.

    Args:
        sweep: Sine-sweep log, or None.
        logs: Every log given.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        The limits, ``f_bw`` None when there is no sweep.
    """
    return ActuatorLimits(
        f_bw=bandwidth(sweep, input_signal) if sweep is not None else None,
        delta_rate=rate_limit(logs),
    )


# Main computation function, it calculates f_bw, one of the (d) params
def bandwidth(sweep: EpsLog, input_signal: str) -> float | None:
    """Frequency where the angle stops following the input torque.

    Gain ``|H| = |CSD(u, y)| / PSD(u)`` on the coherent bins only. The reference
    is the gain at the lowest coherent bin.

    Args:
        sweep: Sine-sweep log.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        ``f_bw`` in Hz, or None if the gain never drops ``BANDWIDTH_DROP_DB``
        inside the swept range.
    """
    u, y = getattr(sweep, input_signal), sweep.delta_sw
    fs = 1.0 / float(np.median(np.diff(sweep.t)))
    nperseg = min(len(u), 1024)
    f, P_uu = welch(u, fs=fs, nperseg=nperseg)
    _, P_uy = csd(u, y, fs=fs, nperseg=nperseg)
    _, coh = coherence(u, y, fs=fs, nperseg=nperseg)

    ok = (f > 0) & (coh >= MIN_COHERENCE)
    if not ok.any():
        return None
    f, gain_db = f[ok], 20 * np.log10(np.abs(P_uy[ok]) / P_uu[ok])
    below = np.nonzero(gain_db < gain_db[0] + BANDWIDTH_DROP_DB)[0]
    return float(f[below[0]]) if below.size else None


# Main computation function, it calculates delta_rate, one of the (d) params
def rate_limit(logs: list[EpsLog]) -> float:
    """Fastest steering wheel speed in any log.

    Args:
        logs: Every log given.

    Returns:
        ``delta_rate`` in rad/s.
    """
    return float(max(np.max(np.abs(log.delta_sw_dot)) for log in logs))
