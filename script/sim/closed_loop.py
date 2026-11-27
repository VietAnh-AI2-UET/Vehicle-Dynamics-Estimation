"""Closed loop (``lane_keep``): driver M8 + EPS + vehicle on one steering column (FR-S6).

Each step:
1. Driver looks ahead and sets the arm target (``driver``).
2. EPS motor command from torsion bar torque and lane offset, ``tau_d`` late (``eps``).
3. Column moves under hand, motor and tyre torque (``column``).
4. Vehicle moves with the lower column angle (``vehicle``).
"""

import math
from collections import deque
from dataclasses import replace

from . import column, driver, eps, lane
from .config import ChangePoint, SimConfig, Vehicle
from .disturbance import Conditions, conditions_at
from .scenarios import DriverInput, target_speed
from .vehicle import State, initial_state, step


def simulate(
    config: SimConfig, vehicle: Vehicle, change_points: list[ChangePoint]
) -> tuple[list[State], list[Conditions]]:
    """Steps the closed loop every ``dt`` from 0 to ``duration_s``.

    Args:
        config: Scenario config (with ``driver`` and ``eps`` settings).
        vehicle: True vehicle.
        change_points: Disturbance change points (``hands_on`` schedule).

    Returns:
        The true state and the active conditions at every step.
    """
    sc, d = config.scenario, config.driver
    n_steps = int(round(config.duration_s / config.dt))
    delay = deque([(0., 0.)] * max(1, int(round(vehicle.tau_d / config.dt))))
    state, col, delta_arm = initial_state(config), column.Column(), 0.0
    grip = conditions_at(change_points, 0.0).hands_on  # how firmly the hand holds the wheel, 0..1
    states: list[State] = []
    conditions: list[Conditions] = []
    for k in range(n_steps + 1):
        active = conditions_at(change_points, k * config.dt)
        s, offset = lane.project(state.x, state.y, sc)
        heading_error = math.remainder(state.yaw - lane.point(s, sc)[2], 2 * math.pi)
        T_sens = column.torsion_torque(col, vehicle)

        def hand(theta_sw: float, omega_sw: float, target: float = delta_arm, on: float = grip) -> float:
            return on * driver.arm_torque(target, theta_sw, omega_sw, d)

        motor, applied_overlay = delay[0]
        state = replace(state, t=k * config.dt, theta_sw=col.theta_sw, omega_sw=col.omega_sw,
                        T_sens=T_sens, T_EPS=motor, applied_lka_nm=applied_overlay,
                        T_driver=hand(col.theta_sw, col.omega_sw), hands_on=active.hands_on,
                        lateral_offset=offset, driver_grip=grip)
        states.append(state)
        conditions.append(active)
        if k == n_steps:
            break

        col = column.step(col, hand, motor, state.T_aligning, vehicle, config.dt)
        delay.popleft()
        delay.append(eps.controller_outputs(T_sens, offset, heading_error, config.eps))
        target = driver.wanted_angle(state, sc, d, active.driver_target_offset_m)
        delta_arm = driver.arm_lag(delta_arm, target, d, config.dt)
        grip = driver.grip_lag(grip, active.hands_on, d, config.dt)
        if grip < 0.01:
            delta_arm = col.theta_sw  # hands off: the arm rests at the wheel angle, so grabbing it again is smooth
        drive = DriverInput(delta_sw_cmd=delta_arm, v_target=target_speed(config, state.t))
        state = step(state, drive, active, vehicle, config.dt, delta_sw=col.theta_c)
    return states, conditions
