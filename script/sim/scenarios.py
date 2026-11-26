"""Driver input at time t: steering wheel angle and target speed.

``straight`` and ``circle`` (ISO 4138) use the current state; ``step_steer``,
``sine_sweep`` (ISO 7401) and ``slow_ramp`` (EPS) are open loop and depend
on time only. ``lane_keep`` is driven by ``closed_loop.py`` instead.
"""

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
    if kind == "step_steer":
        return _step_steer(config, vehicle, state)
    if kind == "sine_sweep":
        return _sine_sweep(config, vehicle, state)
    if kind == "slow_ramp":
        return _slow_ramp(config, state)
    raise ValueError(f"unknown scenario type {kind!r}")


def _straight(config: SimConfig, state: State) -> DriverInput:
    """Straight line: zero steering, ramped speed.

    Args:
        config: Scenario config.
        state: Current true state.

    Returns:
        Steering command (0) and target speed.
    """
    return DriverInput(delta_sw_cmd=0.0, v_target=target_speed(config, state.t))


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
    return DriverInput(delta_sw_cmd=delta * vehicle.steering_ratio, v_target=target_speed(config, state.t))


def _step_steer(config: SimConfig, vehicle: Vehicle, state: State) -> DriverInput:
    """ISO 7401 step-steer: straight, ramp to the step, hold, ramp back to 0.

    Open loop: the steering depends on time only. The ramp runs at
    ``rate_degs`` from ``t_start``, the step is held for ``hold_s``, then the
    wheel goes back to 0 at the same rate. Positive steering turns left.

    Args:
        config: Scenario config.
        vehicle: True vehicle, used to size the amplitude.
        state: Current true state (holds ``t``).

    Returns:
        Steering command and target speed.
    """
    sc = config.scenario
    t = state.t
    v = target_speed(config, t)
    if t <= sc.t_start:
        return DriverInput(delta_sw_cmd=0.0, v_target=v)
    amplitude = _steady_state_swa(vehicle, v, sc.ay_target)
    t_ramp = amplitude / math.radians(sc.rate_degs)
    t_release = sc.t_start + t_ramp + sc.hold_s
    if t < t_release:
        frac = (t - sc.t_start) / t_ramp
    else:
        frac = 1.0 - (t - t_release) / t_ramp
    return DriverInput(delta_sw_cmd=amplitude * min(max(frac, 0.0), 1.0), v_target=v)


def _sine_sweep(config: SimConfig, vehicle: Vehicle, state: State) -> DriverInput:
    """ISO 7401 sine sweep: straight, then a linear chirp up to the end of the run.

    The frequency rises linearly from ``f_start_hz`` at ``t_start`` to
    ``f_end_hz`` at ``duration_s``. The amplitude fades in over the first
    cycle so the steering has no jump in rate. Open loop: time only.

    Args:
        config: Scenario config.
        vehicle: True vehicle, used to size the amplitude.
        state: Current true state (holds ``t``).

    Returns:
        Steering command and target speed.
    """
    sc = config.scenario
    v = target_speed(config, state.t)
    tau = state.t - sc.t_start
    if tau <= 0:
        return DriverInput(delta_sw_cmd=0.0, v_target=v)
    span = config.duration_s - sc.t_start
    f0, f1 = sc.f_start_hz, sc.f_end_hz
    phase = 2.0 * math.pi * (f0 * tau + 0.5 * (f1 - f0) / span * tau**2)
    fade = min(tau * f0, 1.0)
    amplitude = _steady_state_swa(vehicle, v, sc.ay_target)
    return DriverInput(delta_sw_cmd=fade * amplitude * math.sin(phase), v_target=v)


def _slow_ramp(config: SimConfig, state: State) -> DriverInput:
    """EPS slow ramp: a triangle in steering wheel angle, 0 → +A → −A → 0, repeated.

    Slow enough that inertia and damping hardly matter, so the torque
    mostly shows stiffness and friction. Open loop: time only.

    Args:
        config: Scenario config.
        state: Current true state (holds ``t``).

    Returns:
        Steering command and target speed.
    """
    sc = config.scenario
    A = math.radians(sc.amplitude_deg)
    s = max(state.t - sc.t_start, 0.0) * math.radians(sc.rate_degs) % (4 * A)  # angle travelled in this cycle
    delta = s if s < A else 2 * A - s if s < 3 * A else s - 4 * A
    return DriverInput(delta_sw_cmd=delta, v_target=target_speed(config, state.t))


def _steady_state_swa(vehicle: Vehicle, v: float, ay: float) -> float:
    """Steering wheel angle that gives lateral acceleration ``ay`` in steady state.

    Linear bicycle model: ``δ = (L + K_us·v²) · a_y / v²`` at the road wheel,
    times the steering ratio.

    Args:
        vehicle: True vehicle.
        v: Speed in m/s (> 0).
        ay: Target lateral acceleration in m/s².

    Returns:
        Steering wheel angle in rad.
    """
    L = vehicle.lf + vehicle.lr
    delta = (L + understeer_gradient(vehicle) * v**2) * ay / v**2
    return delta * vehicle.steering_ratio


def target_speed(config: SimConfig, t: float) -> float:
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
