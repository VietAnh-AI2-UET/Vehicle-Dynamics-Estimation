"""EPS motor torque, worked out backwards from the steering wheel angle.

Hands-off EPS test: the driver does not touch the wheel (``T_sens = 0``), so
the motor makes all the torque the column needs to follow the angle:

``T_tot = J_c · δ̈ + B_c · δ̇ + k_tb · δ + T_fric · sign(δ̇)``

The motor command arrives ``tau_d`` late, so it is sent ``tau_d`` early:
``T_EPS(t) = T_tot(t + tau_d)``. This is the column model of
``script/estimators/EPS/column.py`` solved for torque instead of angle.

Closed loop (``lane_keep``) uses ``controller_torque`` instead: assist plus a
lane-keeping stub, on the 2-mass column of ``column.py``.
"""

from dataclasses import replace

import numpy as np

from .config import EpsSettings, Vehicle
from .vehicle import State

# Below this steering wheel speed (rad/s) the column is stuck and friction gives no torque.
STICK_SPEED = 1e-3


def motor_torque(delta_sw: np.ndarray, vehicle: Vehicle, dt: float) -> np.ndarray:
    """EPS motor torque that makes the column follow ``delta_sw``.

    Args:
        delta_sw: True steering wheel angle at every step in rad.
        vehicle: True vehicle (column parameters).
        dt: Step in s.

    Returns:
        ``T_EPS`` at every step in Nm.
    """
    rate = np.gradient(delta_sw, dt)
    accel = np.gradient(rate, dt)
    sliding = np.where(np.abs(rate) > STICK_SPEED, np.sign(rate), 0.0)
    total = vehicle.J_c * accel + vehicle.B_c * rate + vehicle.k_tb * delta_sw + vehicle.T_fric * sliding
    t = np.arange(len(delta_sw)) * dt
    return np.interp(t + vehicle.tau_d, t, total)


def fill_hands_off(states: list[State], vehicle: Vehicle, dt: float) -> list[State]:
    """Open loop: puts the hands-off ``T_EPS`` of ``motor_torque`` into every state.

    Args:
        states: True states of an open-loop run.
        vehicle: True vehicle.
        dt: Step in s.

    Returns:
        The same states with ``T_EPS`` set.
    """
    torque = motor_torque(np.array([s.delta_sw for s in states]), vehicle, dt)
    return [replace(s, T_EPS=float(T)) for s, T in zip(states, torque)]


def controller_torque(T_sens: float, offset: float, heading_error: float, eps: EpsSettings) -> float:
    """Closed-loop motor torque command: ``assist_gain · T_sens + T_LKA``.

    ``T_LKA = −lka_k_offset · offset − lka_k_heading · heading_error``, limited
    to ``±lka_max_Nm``. It steers back to the lane centre.

    Args:
        T_sens: Torsion bar torque in Nm.
        offset: Lateral offset left of the lane centre in m.
        heading_error: Car heading minus lane heading in rad.
        eps: EPS controller settings.

    Returns:
        Motor torque command in Nm (before the ``tau_d`` delay).
    """
    return controller_outputs(T_sens, offset, heading_error, eps)[0]


def controller_outputs(T_sens: float, offset: float, heading_error: float, eps: EpsSettings) -> tuple[float, float]:
    """Total motor command and its autonomous lane-keeping component, both in Nm."""
    command = -eps.lka_k_offset * offset - eps.lka_k_heading * heading_error
    overlay = min(max(command, -eps.lka_max_Nm), eps.lka_max_Nm)
    return eps.assist_gain * T_sens + overlay, overlay
