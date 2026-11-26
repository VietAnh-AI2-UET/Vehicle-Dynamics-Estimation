"""Linear bicycle model: predicts r, vy, a_y from delta and v for a given parameter set.

Flat road, linear tyres (``Fy = C · α``), road wheel angle ``δ = δ_sw / i_s``.
"""

from dataclasses import dataclass

import numpy as np

from .inputs import EgoLog

# Below this speed the slip angles are ill-defined; the model uses this speed instead.
V_MIN = 1.0


@dataclass
class BicycleParams:
    """Parameters of the linear bicycle model, SI units.

    Attributes:
        m: Mass in kg.
        Iz: Yaw inertia in kg·m².
        lf: CoG to front axle in m.
        lr: CoG to rear axle in m.
        Cf: Front axle cornering stiffness in N/rad.
        Cr: Rear axle cornering stiffness in N/rad.
        steering_ratio: Steering wheel angle / road wheel angle.
    """

    m: float
    Iz: float
    lf: float
    lr: float
    Cf: float
    Cr: float
    steering_ratio: float


@dataclass
class Prediction:
    """Model output for one log, on the log's time grid.

    Attributes:
        name: Manoeuvre name of the log.
        t: Time in s.
        r: Predicted yaw rate in rad/s.
        vy: Predicted lateral velocity in m/s.
        a_y: Predicted lateral acceleration in m/s².
    """

    name: str
    t: np.ndarray
    r: np.ndarray
    vy: np.ndarray
    a_y: np.ndarray


# Main computation function, it calculate the predicted r, vy, a_y
# by integrating the bicycle model over the log's steering and speed
def simulate(params: BicycleParams, log: EgoLog) -> Prediction:
    """Runs the bicycle model on the log's measured steering and speed.

    Starts from ``vy = 0`` and ``r`` = the first measured yaw rate. Each step
    is one RK4 step with ``delta`` and ``v`` linearly interpolated between samples.

    Args:
        params: Model parameters.
        log: Log that supplies ``t``, ``delta_sw`` and ``v``.

    Returns:
        Predicted ``r``, ``vy`` and ``a_y`` at every sample of the log.
    """
    n = len(log.t)
    delta = log.delta_sw / params.steering_ratio
    r = np.empty(n)
    vy = np.empty(n)
    a_y = np.empty(n)
    vy_k, r_k = 0.0, float(log.r[0])
    for k in range(n):
        d_k, v_k = float(delta[k]), float(log.v[k])
        vy[k], r[k] = vy_k, r_k
        a_y[k] = lateral_acceleration(vy_k, r_k, d_k, v_k, params)
        if k == n - 1:
            break
        dt = float(log.t[k + 1] - log.t[k])
        d_n, v_n = float(delta[k + 1]), float(log.v[k + 1])
        d_m, v_m = 0.5 * (d_k + d_n), 0.5 * (v_k + v_n)
        k1 = derivatives(vy_k, r_k, d_k, v_k, params)
        k2 = derivatives(vy_k + 0.5 * dt * k1[0], r_k + 0.5 * dt * k1[1], d_m, v_m, params)
        k3 = derivatives(vy_k + 0.5 * dt * k2[0], r_k + 0.5 * dt * k2[1], d_m, v_m, params)
        k4 = derivatives(vy_k + dt * k3[0], r_k + dt * k3[1], d_n, v_n, params)
        vy_k += dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        r_k += dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
    return Prediction(name=log.name, t=log.t, r=r, vy=vy, a_y=a_y)


def derivatives(vy: float, r: float, delta: float, v: float, params: BicycleParams) -> tuple[float, float]:
    """State derivatives of the linear bicycle model.

    Args:
        vy: Lateral velocity in m/s.
        r: Yaw rate in rad/s.
        delta: Road wheel angle in rad.
        v: Forward speed in m/s.
        params: Model parameters.

    Returns:
        ``(vy_dot, r_dot)`` in m/s² and rad/s².
    """
    Fyf, Fyr = _axle_forces(vy, r, delta, v, params)
    vy_dot = (Fyf + Fyr) / params.m - max(v, V_MIN) * r
    r_dot = (params.lf * Fyf - params.lr * Fyr) / params.Iz
    return vy_dot, r_dot


def lateral_acceleration(vy: float, r: float, delta: float, v: float, params: BicycleParams) -> float:
    """Lateral acceleration the accelerometer would see, ``a_y = (Fyf + Fyr) / m``.

    Args:
        vy: Lateral velocity in m/s.
        r: Yaw rate in rad/s.
        delta: Road wheel angle in rad.
        v: Forward speed in m/s.
        params: Model parameters.

    Returns:
        ``a_y`` in m/s².
    """
    Fyf, Fyr = _axle_forces(vy, r, delta, v, params)
    return (Fyf + Fyr) / params.m


# Fallback computation function for K_us, used when there is no circle log
def understeer_gradient(params: BicycleParams) -> float:
    """Understeer gradient ``K_us = m / L · (lr / Cf − lf / Cr)``.

    Args:
        params: Model parameters.

    Returns:
        ``K_us`` in rad/(m/s²).
    """
    L = params.lf + params.lr
    return params.m / L * (params.lr / params.Cf - params.lf / params.Cr)


def _axle_forces(vy: float, r: float, delta: float, v: float, params: BicycleParams) -> tuple[float, float]:
    """Linear axle lateral forces ``Fy = C · α``.

    Args:
        vy: Lateral velocity in m/s.
        r: Yaw rate in rad/s.
        delta: Road wheel angle in rad.
        v: Forward speed in m/s (``V_MIN`` is used below it).
        params: Model parameters.

    Returns:
        ``(Fyf, Fyr)`` in N.
    """
    v = max(v, V_MIN)
    alpha_f = delta - (vy + params.lf * r) / v
    alpha_r = -(vy - params.lr * r) / v
    return params.Cf * alpha_f, params.Cr * alpha_r
