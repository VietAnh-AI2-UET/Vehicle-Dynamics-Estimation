"""Driver input at time t: steering wheel angle and target speed."""

from dataclasses import dataclass

from .config import SimConfig, Vehicle
from .vehicle import State


@dataclass
class DriverInput:
    """What the driver (steering robot + speed controller) asks for.

    Attributes:
        delta_sw_cmd: Steering wheel angle command in rad.
        v_target: Target speed in m/s.
    """

    delta_sw_cmd: float = 0.0
    v_target: float = 0.0


def driver_input(config: SimConfig, vehicle: Vehicle, state: State) -> DriverInput:
    """Computes the driver input for the current state.

    Picks the scenario function from ``config.scenario.type``.

    Args:
        config: Scenario config.
        vehicle: True vehicle, used by the path controller.
        state: Current true state (holds ``t``).

    Returns:
        Steering command and target speed.

    Raises:
        ValueError: If the scenario type is unknown.
    """
    # TODO: dispatch to _straight or _circle on config.scenario.type
    return DriverInput()


def _straight(config: SimConfig, state: State) -> DriverInput:
    """Straight line: zero steering, ramped speed.

    Args:
        config: Scenario config.
        state: Current true state.

    Returns:
        Steering command (0) and target speed.
    """
    # TODO: delta_sw_cmd = 0, v_target = _target_speed(config, state.t)
    return DriverInput()


def _circle(config: SimConfig, vehicle: Vehicle, state: State) -> DriverInput:
    """Constant radius circle (ISO 4138): steer to hold ``radius_m``, ramped speed.

    A simple path controller: feed-forward steering from the radius plus
    feedback on the radius error.

    Args:
        config: Scenario config.
        vehicle: True vehicle (wheelbase, steering ratio).
        state: Current true state.

    Returns:
        Steering command and target speed.
    """
    # TODO: feed-forward L / R * steering_ratio + feedback on radius error
    return DriverInput()


def _target_speed(config: SimConfig, t: float) -> float:
    """Linear speed ramp from ``v_start_kmh`` to ``v_end_kmh`` over the run.

    Args:
        config: Scenario config.
        t: Simulation time in s.

    Returns:
        Target speed in m/s.
    """
    # TODO: interpolate between v_start and v_end, convert km/h → m/s
    return 0.0
