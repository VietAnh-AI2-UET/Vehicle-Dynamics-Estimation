"""Bicycle + roll + bank model: solves the true state one step forward."""

from dataclasses import dataclass
from typing import TYPE_CHECKING

from .config import SimConfig, Vehicle
from .disturbance import Conditions

if TYPE_CHECKING:
    from .scenarios import DriverInput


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
        delta_sw: Steering wheel angle in rad.
        delta_sw_cmd: Steering wheel angle requested by the driver in rad.
        accel_pedal: Accelerator pedal position in %.
        motor_torque: Front motor torque in Nm.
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


def initial_state(config: SimConfig) -> State:
    """State at t = 0: at the origin, moving at ``v_start_kmh``.

    Args:
        config: Scenario config.

    Returns:
        The initial true state.
    """
    # TODO: set vx from v_start_kmh, everything else 0
    return State()


def step(state: State, driver: "DriverInput", conditions: Conditions, vehicle: Vehicle, dt: float) -> State:
    """Solves the physics one step forward.

    Args:
        state: Current true state.
        driver: Driver input at this step.
        conditions: Conditions active at this step.
        vehicle: True vehicle.
        dt: Step in s.

    Returns:
        The true state at ``t + dt``.
    """
    # TODO: slip angles → tyre forces → derivatives → integrate (bicycle + roll + bank)
    return State()


def slip_angles(state: State, vehicle: Vehicle) -> tuple[float, float]:
    """Front and rear axle slip angles.

    Args:
        state: Current true state (``vx``, ``vy``, ``r``, ``delta_sw``).
        vehicle: True vehicle.

    Returns:
        ``(alpha_f, alpha_r)`` in rad.
    """
    # TODO: alpha_f = delta - (vy + lf·r) / vx, alpha_r = -(vy - lr·r) / vx
    return 0.0, 0.0


def axle_loads(state: State, vehicle: Vehicle, conditions: Conditions) -> tuple[float, float]:
    """Front and rear axle normal loads, including added mass and grade.

    Args:
        state: Current true state (``ax`` for load transfer).
        vehicle: True vehicle.
        conditions: Active conditions (``m_add``, ``grade``).

    Returns:
        ``(Fz_f, Fz_r)`` in N.
    """
    # TODO: static split by lf/lr + longitudinal load transfer
    return 0.0, 0.0


def speed_control(state: State, driver: "DriverInput", vehicle: Vehicle) -> tuple[float, float]:
    """Simple speed controller that tracks the target speed.

    Args:
        state: Current true state.
        driver: Driver input (``v_target``).
        vehicle: True vehicle.

    Returns:
        ``(accel_pedal_pct, motor_torque_Nm)``.
    """
    # TODO: P controller on speed error → motor torque, pedal % from torque
    return 0.0, 0.0


def understeer_gradient(vehicle: Vehicle) -> float:
    """Understeer gradient ``K_us = m / L · (lr / Cf − lf / Cr)``.

    Args:
        vehicle: True vehicle.

    Returns:
        ``K_us`` in rad/(m/s²).
    """
    # TODO: compute from m, lf, lr, Cf, Cr
    return 0.0
