"""Driver input at time t: steering wheel angle and target speed."""

import math
from dataclasses import dataclass

from .config import SimConfig, Vehicle
from .vehicle import State, understeer_gradient

# Circle path controller gains, at the road wheel.
K_RADIUS = 0.02  # rad per m of radius error
K_COURSE = 0.5  # rad per rad of course error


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
    kind = config.scenario.type
    if kind == "straight":
        return _straight(config, state)
    if kind == "circle":
        return _circle(config, vehicle, state)
    raise ValueError(f"unknown scenario type {kind!r}")


def _straight(config: SimConfig, state: State) -> DriverInput:
    """Straight line: zero steering, ramped speed.

    Args:
        config: Scenario config.
        state: Current true state.

    Returns:
        Steering command (0) and target speed.
    """
    return DriverInput(delta_sw_cmd=0.0, v_target=_target_speed(config, state.t))


def _circle(config: SimConfig, vehicle: Vehicle, state: State) -> DriverInput:
    """Constant radius circle (ISO 4138): steer to hold ``radius_m``, ramped speed.

    A simple path controller: feed-forward steering from the radius plus
    feedback on the radius error. The circle is driven to the left, centred
    at ``(0, R)``, starting at the origin heading along +x.

    Args:
        config: Scenario config.
        vehicle: True vehicle (wheelbase, steering ratio).
        state: Current true state.

    Returns:
        Steering command and target speed.
    """
    R = config.scenario.radius_m
    v = max(state.vx, 0.0)
    L = vehicle.lf + vehicle.lr
    feed_forward = L / R + understeer_gradient(vehicle) * v**2 / R

    dx, dy = state.x, state.y - R
    radius_error = math.hypot(dx, dy) - R  # > 0: outside the circle, steer more
    tangent = math.atan2(dy, dx) + math.pi / 2
    course = state.yaw + math.atan2(state.vy, max(state.vx, 0.1))
    course_error = math.atan2(math.sin(tangent - course), math.cos(tangent - course))

    delta = feed_forward + K_RADIUS * radius_error + K_COURSE * course_error
    return DriverInput(delta_sw_cmd=delta * vehicle.steering_ratio, v_target=_target_speed(config, state.t))


def _target_speed(config: SimConfig, t: float) -> float:
    """Linear speed ramp from ``v_start_kmh`` to ``v_end_kmh`` over the run.

    Zero during the first ``standstill_s`` seconds; the ramp covers the rest.

    Args:
        config: Scenario config.
        t: Simulation time in s.

    Returns:
        Target speed in m/s.
    """
    sc = config.scenario
    if t < sc.standstill_s:
        return 0.0
    span = config.duration_s - sc.standstill_s
    frac = min(max((t - sc.standstill_s) / span, 0.0), 1.0) if span > 0 else 1.0
    return (sc.v_start_kmh + frac * (sc.v_end_kmh - sc.v_start_kmh)) / 3.6
