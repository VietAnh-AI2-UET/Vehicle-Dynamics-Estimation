"""Conditions active at time t: bank, grade, sensor biases, Cf/Cr scale, added mass, hands on.

Values hold from one change point until the next and are converted to SI.
"""

import bisect
import math
from dataclasses import dataclass

from .config import ChangePoint


@dataclass
class Conditions:
    """Conditions active at one instant, in SI units.

    Attributes:
        bank: Road bank in rad. Positive tilts the car to its right side.
        grade: Road grade in rad. Positive is uphill.
        b_r: Yaw-rate sensor bias in rad/s.
        b_ax: ``a_x`` sensor bias in m/s².
        b_ay: ``a_y`` sensor bias in m/s².
        Cf_scale: Multiplier on ``Cf``.
        Cr_scale: Multiplier on ``Cr``.
        m_add: Added load in kg.
        hands_on: 1 when the driver holds the wheel, else 0.
    """

    bank: float = 0.0
    grade: float = 0.0
    b_r: float = 0.0
    b_ax: float = 0.0
    b_ay: float = 0.0
    Cf_scale: float = 1.0
    Cr_scale: float = 1.0
    m_add: float = 0.0
    hands_on: float = 0.0
    driver_target_offset_m: float = 0.0


def conditions_at(change_points: list[ChangePoint], t: float) -> Conditions:
    """Returns the conditions active at time ``t``.

    Uses the last change point with ``point.t <= t`` (zero-order hold).

    Args:
        change_points: Change points sorted by ``t``, first one at t = 0.
        t: Simulation time in s.

    Returns:
        The active conditions in SI units.
    """
    # A small tolerance so a change point at 30.0 is active at t = 29.999999999 from float stepping.
    index = bisect.bisect_right([p.t for p in change_points], t + 1e-9) - 1
    return _to_si(change_points[max(index, 0)])


def _to_si(point: ChangePoint) -> Conditions:
    """Converts one change point from file units to SI.

    deg → rad, % grade → rad (``atan(pct / 100)``), deg/s → rad/s.

    Args:
        point: Change point in file units.

    Returns:
        The same conditions in SI units.
    """
    return Conditions(
        bank=math.radians(point.bank_deg),
        grade=math.atan(point.grade_pct / 100.0),
        b_r=math.radians(point.b_r_degs),
        b_ax=point.b_ax,
        b_ay=point.b_ay,
        Cf_scale=point.Cf_scale,
        Cr_scale=point.Cr_scale,
        m_add=point.m_add_kg,
        hands_on=point.hands_on,
        driver_target_offset_m=point.driver_target_offset_m,
    )
