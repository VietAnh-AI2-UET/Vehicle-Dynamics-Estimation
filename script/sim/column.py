"""2-mass steering column for closed loop: steering wheel above the torsion bar, lower column below.

``J_sw · θ̈_sw = T_driver − T_sens − B_sw · θ̇_sw − T_fric_sw · sign(θ̇_sw)``

``J_c · θ̈_c = T_sens + T_EPS − T_aligning − B_c · θ̇_c − T_fric · sign(θ̇_c)``

``T_sens = k_tbar · (θ_sw − θ_c)``

The lower column carries motor and rack, so ``θ_c`` steers the road wheels.
All angles and torques are at the steering wheel. Positive steers left.
"""

from collections.abc import Callable
from dataclasses import dataclass

from .config import Vehicle

# The torsion bar mode is about 10 Hz, so each 10 ms step is split in 1 ms sub-steps.
SUBSTEPS = 10
# Below this speed (rad/s) a mass counts as stuck for friction.
STICK_SPEED = 1e-3


@dataclass
class Column:
    """Column state.

    Attributes:
        theta_sw: Steering wheel angle in rad.
        omega_sw: Steering wheel speed in rad/s.
        theta_c: Lower column angle in rad.
        omega_c: Lower column speed in rad/s.
    """

    theta_sw: float = 0.0
    omega_sw: float = 0.0
    theta_c: float = 0.0
    omega_c: float = 0.0


def torsion_torque(col: Column, vehicle: Vehicle) -> float:
    """Torsion bar torque ``T_sens`` in Nm."""
    return vehicle.k_tbar * (col.theta_sw - col.theta_c)


def step(
    col: Column, hand: Callable[[float, float], float], T_EPS: float, T_aligning: float, vehicle: Vehicle, dt: float
) -> Column:
    """Moves the column one step. ``T_EPS`` and ``T_aligning`` are held over the step.

    Args:
        col: Current column state.
        hand: Driver torque from ``(theta_sw, omega_sw)``, re-evaluated every sub-step.
        T_EPS: Motor torque in Nm.
        T_aligning: Tyre aligning torque in Nm.
        vehicle: True vehicle (column parameters).
        dt: Step in s.

    Returns:
        The new column state.
    """
    h = dt / SUBSTEPS
    th_sw, w_sw, th_c, w_c = col.theta_sw, col.omega_sw, col.theta_c, col.omega_c
    for _ in range(SUBSTEPS):
        T_sens = vehicle.k_tbar * (th_sw - th_c)
        th_sw, w_sw = _mass(th_sw, w_sw, hand(th_sw, w_sw) - T_sens, vehicle.J_sw, vehicle.B_sw, vehicle.T_fric_sw, h)
        th_c, w_c = _mass(th_c, w_c, T_sens + T_EPS - T_aligning, vehicle.J_c, vehicle.B_c, vehicle.T_fric, h)
    return Column(th_sw, w_sw, th_c, w_c)


def _mass(theta: float, omega: float, torque: float, J: float, B: float, T_fric: float, h: float) -> tuple[float, float]:
    """One semi-implicit Euler step of one mass with damping and Coulomb friction.

    Friction can stop the mass but never reverse it within one step.
    """
    if abs(omega) > STICK_SPEED:
        sign = 1.0 if omega > 0 else -1.0
        new = omega + h * (torque - B * omega - T_fric * sign) / J
        if new * sign < 0:
            new = 0.0
    elif abs(torque) > T_fric:
        sign = 1.0 if torque > 0 else -1.0
        new = omega + h * (torque - T_fric * sign) / J
    else:
        new = 0.0
    return theta + h * new, new
