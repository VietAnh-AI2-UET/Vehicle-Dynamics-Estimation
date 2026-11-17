"""EPS motor torque, worked out backwards from the steering wheel angle.

Hands-off EPS test: the driver does not touch the wheel (``T_sens = 0``), so
the motor makes all the torque the column needs to follow the angle:

``T_tot = J_c · δ̈ + B_c · δ̇ + k_tb · δ + T_fric · sign(δ̇)``

The motor command arrives ``tau_d`` late, so it is sent ``tau_d`` early:
``T_EPS(t) = T_tot(t + tau_d)``. This is the column model of
``script/estimators/EPS/column.py`` solved for torque instead of angle.
"""

import numpy as np

from .config import Vehicle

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
