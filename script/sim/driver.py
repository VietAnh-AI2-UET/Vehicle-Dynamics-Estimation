"""Driver model M8: two-point preview, then an arm that pulls the wheel to the wanted angle.

1. Eyes: angles ``θ_near``, ``θ_far`` from the car heading to two lane points
   ``t_near_s`` and ``t_far_s`` ahead.
2. Brain: wanted wheel angle ``δ_des = k_near · θ_near + k_far · θ_far``.
3. Arm lag: ``δ_arm`` follows ``δ_des`` with time constant ``tau_arm``.
4. Arm: spring + damper on the wheel, ``T_driver = grip · [k_arm · (δ_arm − θ_sw) − B_arm · θ̇_sw]``.
5. Grip: follows the 0/1 ``hands_on`` schedule with time constant ``tau_hands``, so the
   hand lets go (or grabs) over a few tenths of a second, not in one step.

Parameters come from the scenario yaml (FR-E1, FR-E2), never from logs.
"""

import math

from . import lane
from .config import DriverSettings, ScenarioSettings
from .vehicle import State


def wanted_angle(state: State, sc: ScenarioSettings, d: DriverSettings, target_offset_m: float = 0.) -> float:
    """Wanted steering wheel angle ``δ_des`` from the two preview points.

    Args:
        state: Current true state.
        sc: Scenario settings (lane).
        d: Driver settings.

    Returns:
        ``δ_des`` in rad.
    """
    s, _ = lane.project(state.x, state.y, sc)
    v = max(state.vx, 1.0)
    return (d.k_near * _angle_to(state, s + v * d.t_near_s, sc, target_offset_m)
            + d.k_far * _angle_to(state, s + v * d.t_far_s, sc, target_offset_m))


def arm_lag(delta_arm: float, delta_des: float, d: DriverSettings, dt: float) -> float:
    """``δ_arm`` one step later: first-order lag towards ``δ_des``."""
    return delta_arm + (delta_des - delta_arm) * (1.0 - math.exp(-dt / d.tau_arm))


def grip_lag(grip: float, hands_on: float, d: DriverSettings, dt: float) -> float:
    """Grip one step later: first-order lag towards ``hands_on`` (0 or 1)."""
    return grip + (hands_on - grip) * (1.0 - math.exp(-dt / d.tau_hands))


def arm_torque(delta_arm: float, theta_sw: float, omega_sw: float, d: DriverSettings) -> float:
    """Hand torque on the steering wheel, hands on, in Nm."""
    return d.k_arm * (delta_arm - theta_sw) - d.B_arm * omega_sw


def _angle_to(state: State, s: float, sc: ScenarioSettings, offset: float) -> float:
    """Angle from the car heading to the lane point at distance ``s``, in rad (left +)."""
    x, y, heading = lane.point(s, sc)
    x -= offset * math.sin(heading)
    y += offset * math.cos(heading)
    angle = math.atan2(y - state.y, x - state.x) - state.yaw
    return math.atan2(math.sin(angle), math.cos(angle))
