"""Lane centre line of ``lane_keep``: straight along +x, then a left curve of radius ``radius_m``.

``s`` is the distance along the line. Lateral offset is positive left of the line.
"""

import math

from .config import ScenarioSettings


def point(s: float, sc: ScenarioSettings) -> tuple[float, float, float]:
    """Lane centre at distance ``s``.

    Args:
        s: Distance along the line in m.
        sc: Scenario settings (``curve_start_m``, ``radius_m``).

    Returns:
        ``(x, y, heading)`` in m, m, rad.
    """
    s0, R = sc.curve_start_m, sc.radius_m
    if s <= s0:
        return s, 0.0, 0.0
    phi = (s - s0) / R
    return s0 + R * math.sin(phi), R * (1.0 - math.cos(phi)), phi


def project(x: float, y: float, sc: ScenarioSettings) -> tuple[float, float]:
    """Closest point of the line to ``(x, y)``.

    Args:
        x: X position in m.
        y: Y position in m.
        sc: Scenario settings.

    Returns:
        ``(s, offset)``: distance along the line and lateral offset (left +) in m.
    """
    s0, R = sc.curve_start_m, sc.radius_m
    if x <= s0:
        return x, y
    phi = math.atan2(x - s0, R - y)  # angle swept from the curve start, seen from the centre (s0, R)
    return s0 + R * phi, R - math.hypot(x - s0, y - R)
