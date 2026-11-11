"""Linear bicycle model: predicts r, vy, a_y from delta and v for a given parameter set.

Flat road, linear tyres (``Fy = C · α``), road wheel angle ``δ = δ_sw / i_s``.
"""

from dataclasses import dataclass

import numpy as np

from .inputs import EgoLog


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


def simulate(params: BicycleParams, log: EgoLog) -> Prediction:
    """Runs the bicycle model on the log's measured steering and speed.

    Starts from ``vy = 0`` and ``r`` = the first measured yaw rate.

    Args:
        params: Model parameters.
        log: Log that supplies ``t``, ``delta_sw`` and ``v``.

    Returns:
        Predicted ``r``, ``vy`` and ``a_y`` at every sample of the log.
    """
    # TODO: integrate derivatives() step by step over log.t
    return Prediction(name=log.name, t=log.t, r=log.r, vy=log.r, a_y=log.a_y)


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
    # TODO: slip angles → axle forces → vy_dot = (Fyf + Fyr) / m - v·r, r_dot = (lf·Fyf - lr·Fyr) / Iz
    return 0.0, 0.0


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
    # TODO: sum of axle forces / m
    return 0.0


def understeer_gradient(params: BicycleParams) -> float:
    """Understeer gradient ``K_us = m / L · (lr / Cf − lf / Cr)``.

    Args:
        params: Model parameters.

    Returns:
        ``K_us`` in rad/(m/s²).
    """
    # TODO: compute from m, lf, lr, Cf, Cr
    return 0.0
