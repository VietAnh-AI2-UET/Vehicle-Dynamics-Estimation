"""1-mass steering column model: input torque → steering wheel angle.

``J_c · δ̈ = T_in(t − tau_d) + T_sens − B_c · δ̇ − k_tb · δ − T_fric · sign(δ̇)``

``T_in`` is ``T_req`` or ``T_EPS``. ``k_tb · δ`` stands in for the torsion bar
until a 2-mass model is needed.
"""

from dataclasses import dataclass

import numpy as np

from .inputs import EpsLog

# Below this speed (rad/s) friction is treated as stuck, not sliding.
STICK_SPEED = 1e-3


@dataclass
class ColumnParams:
    """Column parameters, SI units.

    Attributes:
        J_c: Column inertia in kg·m².
        B_c: Column damping in Nm·s/rad.
        k_tb: Torsion bar stiffness in Nm/rad.
        T_fric: Coulomb friction in Nm.
        tau_d: Input delay in s.
    """

    J_c: float
    B_c: float
    k_tb: float
    T_fric: float
    tau_d: float


@dataclass
class Prediction:
    """Model output for one log, on the log's time grid.

    Attributes:
        name: Manoeuvre name of the log.
        t: Time in s.
        delta_sw: Predicted steering wheel angle in rad.
    """

    name: str
    t: np.ndarray
    delta_sw: np.ndarray


def simulate(params: ColumnParams, log: EpsLog, input_signal: str) -> Prediction:
    """Runs the column on the log's input torque, starting from the first measured angle.

    Semi-implicit Euler on the log's own time steps. Friction may stop the
    column but never reverse it within one step.

    Args:
        params: Column parameters.
        log: Log that supplies ``t``, the input torque and ``T_sens``.
        input_signal: ``"T_req"`` or ``"T_EPS"``.

    Returns:
        Predicted ``delta_sw`` at every sample of the log.
    """
    T_in = np.interp(log.t - params.tau_d, log.t, getattr(log, input_signal))
    n = len(log.t)
    out = np.empty(n)
    delta, omega = float(log.delta_sw[0]), float(log.delta_sw_dot[0])
    for k in range(n):
        out[k] = delta
        if k == n - 1:
            break
        dt = float(log.t[k + 1] - log.t[k])
        _, omega_dot = derivatives(delta, omega, float(T_in[k]), float(log.T_sens[k]), params)
        new_omega = omega + dt * omega_dot
        if omega * new_omega < 0.0:  # friction stops the column, it does not push it back
            new_omega = 0.0
        omega = new_omega
        delta += dt * omega
    return Prediction(name=log.name, t=log.t, delta_sw=out)


def derivatives(
    delta: float, delta_dot: float, T_in: float, T_sens: float, params: ColumnParams
) -> tuple[float, float]:
    """State derivatives of the column.

    Args:
        delta: Steering wheel angle in rad.
        delta_dot: Steering wheel speed in rad/s.
        T_in: Delayed input torque in Nm.
        T_sens: Torsion bar torque in Nm.
        params: Column parameters.

    Returns:
        ``(delta_dot, delta_ddot)`` in rad/s and rad/s².
    """
    T_net = T_in + T_sens - params.B_c * delta_dot - params.k_tb * delta
    return delta_dot, (T_net + friction(delta_dot, T_net, params)) / params.J_c


def friction(delta_dot: float, T_net: float, params: ColumnParams) -> float:
    """Coulomb friction torque.

    Args:
        delta_dot: Steering wheel speed in rad/s.
        T_net: Sum of the other torques in Nm (decides stick vs slide).
        params: Column parameters.

    Returns:
        Friction torque in Nm, opposing motion.
    """
    if abs(delta_dot) > STICK_SPEED:
        return -params.T_fric * np.sign(delta_dot)
    if abs(T_net) <= params.T_fric:
        return -T_net  # stuck: friction cancels everything else
    return -params.T_fric * np.sign(T_net)
