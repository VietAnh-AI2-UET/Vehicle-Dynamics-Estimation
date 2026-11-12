"""Actuator limits read straight from the logs (FR-D3): bandwidth and rate limit.

``tau_d`` is the third FR-D3 output; it comes from the column fit, not from here.
"""

from dataclasses import dataclass

from .inputs import EpsLog

# Bandwidth = frequency where angle/torque gain falls this far below its low-frequency value.
BANDWIDTH_DROP_DB = -3.0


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
    # TODO: bandwidth(sweep) if sweep, rate_limit(logs)
    raise NotImplementedError


def bandwidth(sweep: EpsLog, input_signal: str) -> float:
    """Frequency where the angle stops following the input torque.

    Args:
        sweep: Sine-sweep log.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        ``f_bw`` in Hz.
    """
    # TODO: angle/torque frequency response, first crossing of BANDWIDTH_DROP_DB
    raise NotImplementedError


def rate_limit(logs: list[EpsLog]) -> float:
    """Fastest steering wheel speed in any log.

    Args:
        logs: Every log given.

    Returns:
        ``delta_rate`` in rad/s.
    """
    # TODO: max |delta_sw_dot| over all logs
    raise NotImplementedError
