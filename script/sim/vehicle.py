"""Bicycle + roll + bank model: solves the true state one step forward.

Axes: x forward, y left, z up. Positive ``r`` turns left. Positive bank tilts
the car to its right side, so gravity pulls it to the right and the
accelerometer reads ``+g·sin(bank)``. Positive grade is uphill.

Body roll is a side output: it does not feed back into the lateral dynamics.
"""

import math
from dataclasses import dataclass, replace
from typing import TYPE_CHECKING

from .config import SimConfig, Vehicle
from .disturbance import Conditions
from .tyre import lateral_force

if TYPE_CHECKING:
    from .scenarios import DriverInput

G = 9.81

# Below this speed the tyre model is ill-defined; lateral motion follows the kinematic model.
V_LOW = 1.0  # m/s
# Steering robot: first-order lag from command to angle.
STEER_ROBOT_TAU = 0.05  # s
# Speed controller gain: requested acceleration per unit speed error.
SPEED_GAIN = 2.0  # 1/s
# Front motor torque limit, both drive and regen.
MAX_MOTOR_TORQUE = 300.0  # Nm
# Roll inertia about the roll axis as a fraction of m·(track/2)², and roll damping ratio.
ROLL_INERTIA_FACTOR = 0.5
ROLL_DAMPING_RATIO = 0.5


@dataclass
class State:
    """True vehicle state at one instant, in SI units.

    Attributes:
        t: Time in s.
        x: X position in m.
        y: Y position in m.
        yaw: Heading in rad.
        vx: Forward velocity at CoG in m/s.
        vy: Lateral velocity at CoG in m/s.
        r: Yaw rate in rad/s.
        roll: Body roll angle (without bank) in rad.
        roll_rate: Body roll rate in rad/s.
        ax: Forward acceleration in m/s².
        ay: Lateral acceleration in m/s².
        delta_sw: Steering angle that steers the road wheels, at the steering wheel, in rad.
            Closed loop: the lower column angle.
        delta_sw_cmd: Steering wheel angle requested by the driver in rad.
        accel_pedal: Accelerator pedal position in %.
        motor_torque: Front motor torque in Nm.
        theta_sw: Steering wheel angle the sensor reads, in rad. Open loop: equals ``delta_sw``.
        T_sens: Torsion bar torque in Nm. Open loop (hands off): 0.
        T_EPS: EPS motor torque in Nm.
        T_aligning: Tyre aligning torque at the steering wheel in Nm. Positive opposes left steering.
        T_driver: Driver hand torque in Nm. Open loop: 0.
        hands_on: Simulated hands-on schedule, 0 or 1.
        lateral_offset: Offset left of the lane centre in m. ``lane_keep`` only, else 0.
        omega_sw: Instantaneous handwheel speed in rad/s for closed-loop exports.
        driver_grip: Simulated arm coupling from 0 to 1, for closed-loop scoring.
    """

    t: float = 0.0
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    vx: float = 0.0
    vy: float = 0.0
    r: float = 0.0
    roll: float = 0.0
    roll_rate: float = 0.0
    ax: float = 0.0
    ay: float = 0.0
    delta_sw: float = 0.0
    delta_sw_cmd: float = 0.0
    accel_pedal: float = 0.0
    motor_torque: float = 0.0
    theta_sw: float = 0.0
    T_sens: float = 0.0
    T_EPS: float = 0.0
    T_aligning: float = 0.0
    T_driver: float = 0.0
    hands_on: float = 0.0
    lateral_offset: float = 0.0
    omega_sw: float = 0.0
    driver_grip: float | None = None
    applied_lka_nm: float | None = None


def initial_state(config: SimConfig) -> State:
    """State at t = 0: at the origin, moving at ``v_start_kmh``.

    With ``standstill_s > 0`` the car starts at rest instead. ``lane_keep``
    starts ``lane_offset_m`` left of the lane.

    Args:
        config: Scenario config.

    Returns:
        The initial true state.
    """
    vx = 0.0 if config.scenario.standstill_s > 0 else config.scenario.v_start_kmh / 3.6
    y = config.scenario.lane_offset_m if config.scenario.type == "lane_keep" else 0.0
    return State(vx=vx, y=y, lateral_offset=y)


def step(
    state: State, driver: "DriverInput", conditions: Conditions, vehicle: Vehicle, dt: float,
    delta_sw: float | None = None,
) -> State:
    """Solves the physics one step forward.

    Steering and motor torque are held over the step; the rigid-body states
    are integrated with RK4.

    Args:
        state: Current true state.
        driver: Driver input at this step.
        conditions: Conditions active at this step.
        vehicle: True vehicle.
        dt: Step in s.
        delta_sw: Steering angle from the column (closed loop). None: the
            steering robot follows ``driver.delta_sw_cmd``.

    Returns:
        The true state at ``t + dt``.
    """
    pedal, torque = speed_control(state, driver, vehicle)
    robot = delta_sw is None
    if robot:
        delta_sw = state.delta_sw + (driver.delta_sw_cmd - state.delta_sw) * (1.0 - math.exp(-dt / STEER_ROBOT_TAU))
    loads = axle_loads(state, vehicle, conditions)

    def deriv(s: State) -> tuple[list[float], float, float]:
        return _derivatives(s, delta_sw, torque, loads, vehicle, conditions)

    s0 = replace(state, delta_sw=delta_sw, motor_torque=torque, accel_pedal=pedal)
    keys = ("x", "y", "yaw", "vx", "vy", "r", "roll", "roll_rate")

    def shifted(k: list[float], h: float) -> State:
        return replace(s0, **{name: getattr(s0, name) + h * dk for name, dk in zip(keys, k)})

    k1, _, _ = deriv(s0)
    k2, _, _ = deriv(shifted(k1, 0.5 * dt))
    k3, _, _ = deriv(shifted(k2, 0.5 * dt))
    k4, _, _ = deriv(shifted(k3, dt))
    k = [(a + 2 * b + 2 * c + d) / 6.0 for a, b, c, d in zip(k1, k2, k3, k4)]
    new = shifted(k, dt)
    new = replace(new, t=state.t + dt, vx=max(new.vx, 0.0), delta_sw_cmd=driver.delta_sw_cmd)

    if new.vx < V_LOW:
        # Kinematic bicycle at walking speed: no tyre slip.
        delta = delta_sw / vehicle.steering_ratio
        r_kin = new.vx * math.tan(delta) / (vehicle.lf + vehicle.lr)
        new = replace(new, r=r_kin, vy=vehicle.lr * r_kin)

    _, ax, ay = deriv(new)
    new = replace(new, ax=ax, ay=ay, theta_sw=delta_sw if robot else state.theta_sw)
    return replace(new, T_aligning=aligning_torque(new, vehicle, conditions))


def aligning_torque(state: State, vehicle: Vehicle, conditions: Conditions) -> float:
    """Tyre aligning torque at the steering wheel: ``Fyf · trail / steering_ratio``.

    Positive opposes left steering (pushes the wheel back to centre).

    Args:
        state: True state (``delta_sw``, ``vx``, ``vy``, ``r``, ``ax``).
        vehicle: True vehicle.
        conditions: Active conditions.

    Returns:
        ``T_aligning`` in Nm.
    """
    alpha_f, _ = slip_angles(state, vehicle)
    Fyf = lateral_force(alpha_f, axle_loads(state, vehicle, conditions)[0], vehicle.Cf, vehicle, conditions.Cf_scale)
    return Fyf * vehicle.trail_m / vehicle.steering_ratio


def _derivatives(
    s: State, delta_sw: float, torque: float, loads: tuple[float, float], vehicle: Vehicle, cond: Conditions
) -> tuple[list[float], float, float]:
    """Time derivatives of the rigid-body states, plus the CoG accelerations.

    Args:
        s: State to evaluate at.
        delta_sw: Steering wheel angle held over the step, rad.
        torque: Front motor torque held over the step, Nm.
        loads: ``(Fz_f, Fz_r)`` held over the step, N.
        vehicle: True vehicle.
        cond: Active conditions.

    Returns:
        Derivatives of ``x, y, yaw, vx, vy, r, roll, roll_rate``, then the
        kinematic ``ax`` and ``ay`` (without gravity) in m/s².
    """
    m = vehicle.m + cond.m_add
    delta = delta_sw / vehicle.steering_ratio
    alpha_f, alpha_r = slip_angles(replace(s, delta_sw=delta_sw), vehicle)
    Fyf = lateral_force(alpha_f, loads[0], vehicle.Cf, vehicle, cond.Cf_scale)
    Fyr = lateral_force(alpha_r, loads[1], vehicle.Cr, vehicle, cond.Cr_scale)
    Fxf = torque * vehicle.gear_ratio / vehicle.wheel_radius

    Fx = Fxf * math.cos(delta) - Fyf * math.sin(delta)
    Fy = Fxf * math.sin(delta) + Fyf * math.cos(delta) + Fyr
    Mz = vehicle.lf * (Fxf * math.sin(delta) + Fyf * math.cos(delta)) - vehicle.lr * Fyr

    ax = Fx / m  # kinematic acceleration of the CoG in body axes
    ay = Fy / m
    vx_dot = ax + s.vy * s.r - G * math.sin(cond.grade)
    vy_dot = ay - s.vx * s.r - G * math.sin(cond.bank)
    r_dot = Mz / vehicle.Iz
    ax_cog = vx_dot - s.vy * s.r
    ay_cog = vy_dot + s.vx * s.r

    Ixx = ROLL_INERTIA_FACTOR * m * (vehicle.track / 2) ** 2
    c_roll = 2 * ROLL_DAMPING_RATIO * math.sqrt(vehicle.roll_stiffness * Ixx)
    roll_acc = (
        m * ay_cog * vehicle.h_cg + m * G * vehicle.h_cg * math.sin(s.roll)
        - vehicle.roll_stiffness * s.roll - c_roll * s.roll_rate
    ) / Ixx

    x_dot = s.vx * math.cos(s.yaw) - s.vy * math.sin(s.yaw)
    y_dot = s.vx * math.sin(s.yaw) + s.vy * math.cos(s.yaw)
    return [x_dot, y_dot, s.r, vx_dot, vy_dot, r_dot, s.roll_rate, roll_acc], ax_cog, ay_cog


def slip_angles(state: State, vehicle: Vehicle) -> tuple[float, float]:
    """Front and rear axle slip angles.

    Args:
        state: Current true state (``vx``, ``vy``, ``r``, ``delta_sw``).
        vehicle: True vehicle.

    Returns:
        ``(alpha_f, alpha_r)`` in rad.
    """
    vx = max(state.vx, V_LOW)
    delta = state.delta_sw / vehicle.steering_ratio
    alpha_f = delta - math.atan((state.vy + vehicle.lf * state.r) / vx)
    alpha_r = -math.atan((state.vy - vehicle.lr * state.r) / vx)
    return alpha_f, alpha_r


def axle_loads(state: State, vehicle: Vehicle, conditions: Conditions) -> tuple[float, float]:
    """Front and rear axle normal loads, including added mass and grade.

    Args:
        state: Current true state (``ax`` for load transfer).
        vehicle: True vehicle.
        conditions: Active conditions (``m_add``, ``grade``).

    Returns:
        ``(Fz_f, Fz_r)`` in N.
    """
    m = vehicle.m + conditions.m_add
    L = vehicle.lf + vehicle.lr
    weight = m * G * math.cos(conditions.grade) * math.cos(conditions.bank)
    transfer = m * vehicle.h_cg * (state.ax + G * math.sin(conditions.grade)) / L
    return weight * vehicle.lr / L - transfer, weight * vehicle.lf / L + transfer


def speed_control(state: State, driver: "DriverInput", vehicle: Vehicle) -> tuple[float, float]:
    """Simple speed controller that tracks the target speed.

    Args:
        state: Current true state.
        driver: Driver input (``v_target``).
        vehicle: True vehicle.

    Returns:
        ``(accel_pedal_pct, motor_torque_Nm)``.
    """
    if driver.v_target <= 0.0 and state.vx < V_LOW:
        return 0.0, 0.0  # parked: no creep, no reverse
    accel = SPEED_GAIN * (driver.v_target - state.vx)
    torque = vehicle.m * accel * vehicle.wheel_radius / vehicle.gear_ratio
    torque = min(max(torque, -MAX_MOTOR_TORQUE), MAX_MOTOR_TORQUE)
    pedal = 100.0 * max(torque, 0.0) / MAX_MOTOR_TORQUE
    return pedal, torque


def understeer_gradient(vehicle: Vehicle) -> float:
    """Understeer gradient ``K_us = m / L · (lr / Cf − lf / Cr)``.

    Args:
        vehicle: True vehicle.

    Returns:
        ``K_us`` in rad/(m/s²).
    """
    L = vehicle.lf + vehicle.lr
    return vehicle.m / L * (vehicle.lr / vehicle.Cf - vehicle.lf / vehicle.Cr)
