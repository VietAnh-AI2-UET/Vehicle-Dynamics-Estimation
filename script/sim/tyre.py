"""Pacejka tyre model: slip angle to lateral force."""

from .config import Vehicle


def lateral_force(alpha: float, normal_load: float, vehicle: Vehicle, scale: float = 1.0) -> float:
    """Lateral axle force from the Pacejka magic formula.

    ``Fy = scale · D · Fz · sin(C · atan(B·α − E·(B·α − atan(B·α))))``

    Args:
        alpha: Slip angle in rad.
        normal_load: Axle normal load ``Fz`` in N.
        vehicle: True vehicle (Pacejka B, C, D, E).
        scale: Cornering stiffness multiplier (``Cf_scale`` or ``Cr_scale``).

    Returns:
        Lateral force in N.
    """
    # TODO: evaluate the magic formula
    return 0.0
