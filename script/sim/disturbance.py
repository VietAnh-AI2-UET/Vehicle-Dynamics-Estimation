"""Conditions active at time t: bank, grade, sensor biases, Cf/Cr scale, added mass, hand torque.

Values hold from one change point until the next and are converted to SI.
"""

from dataclasses import dataclass

from .config import ChangePoint


@dataclass
class Conditions:
    """Conditions active at one instant, in SI units.

    Attributes:
        bank: Road bank in rad.
        grade: Road grade in rad.
        b_r: Yaw-rate sensor bias in rad/s.
        b_ax: ``a_x`` sensor bias in m/s².
        b_ay: ``a_y`` sensor bias in m/s².
        Cf_scale: Multiplier on ``Cf``.
        Cr_scale: Multiplier on ``Cr``.
        m_add: Added load in kg.
        T_hands: Driver hand torque on the column in Nm.
    """

    bank: float = 0.0
    grade: float = 0.0
    b_r: float = 0.0
    b_ax: float = 0.0
    b_ay: float = 0.0
    Cf_scale: float = 1.0
    Cr_scale: float = 1.0
    m_add: float = 0.0
    T_hands: float = 0.0


def conditions_at(change_points: list[ChangePoint], t: float) -> Conditions:
    """Returns the conditions active at time ``t``.

    Uses the last change point with ``point.t <= t`` (zero-order hold).

    Args:
        change_points: Change points sorted by ``t``, first one at t = 0.
        t: Simulation time in s.

    Returns:
        The active conditions in SI units.
    """
    # TODO: find the last change point with point.t <= t, convert it to SI
    return Conditions()


def _to_si(point: ChangePoint) -> Conditions:
    """Converts one change point from file units to SI.

    deg → rad, % grade → rad (``atan(pct / 100)``), deg/s → rad/s.

    Args:
        point: Change point in file units.

    Returns:
        The same conditions in SI units.
    """
    # TODO: convert bank_deg, grade_pct, b_r_degs; copy the other fields
    return Conditions()
