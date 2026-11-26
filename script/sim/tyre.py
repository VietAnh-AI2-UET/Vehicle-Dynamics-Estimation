"""Pacejka tyre model: slip angle to lateral force."""

import math

from .config import Vehicle


def lateral_force(
    alpha: float, normal_load: float, cornering_stiffness: float, vehicle: Vehicle, scale: float = 1.0
) -> float:
    """Lateral axle force from the Pacejka magic formula.

    ``Fy = scale · D · Fz · sin(C · atan(B·α − E·(B·α − atan(B·α))))``

    ``B = cornering_stiffness / (C · D · Fz)``, so the slope at ``α = 0`` is
    exactly ``scale · cornering_stiffness`` at any load, and the peak force is
    ``scale · D · Fz``.

    Args:
        alpha: Slip angle in rad.
        normal_load: Axle normal load ``Fz`` in N.
        cornering_stiffness: Axle cornering stiffness ``Cf`` or ``Cr`` in N/rad.
        vehicle: True vehicle (Pacejka C, D, E).
        scale: Cornering stiffness multiplier (``Cf_scale`` or ``Cr_scale``).

    Returns:
        Lateral force in N.
    """
    if normal_load <= 0.0:
        return 0.0
    C, D, E = vehicle.pacejka_C, vehicle.pacejka_D, vehicle.pacejka_E
    B = cornering_stiffness / (C * D * normal_load)
    Ba = B * alpha
    return scale * D * normal_load * math.sin(C * math.atan(Ba - E * (Ba - math.atan(Ba))))
