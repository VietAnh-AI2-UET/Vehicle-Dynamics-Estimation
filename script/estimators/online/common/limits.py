"""Clamps and gates shared by the online modules. Plain scalar code, easy to port to C."""


def clamp(x: float, lo: float, hi: float) -> float:
    """Limits ``x`` to ``[lo, hi]``.

    Args:
        x: Value.
        lo: Lower bound.
        hi: Upper bound.

    Returns:
        ``x`` moved inside the bounds.
    """
    return lo if x < lo else hi if x > hi else x


def band(center: float, fraction: float) -> tuple[float, float]:
    """Bounds ``center · (1 ± fraction)``, ordered low to high even for a negative center.

    Args:
        center: Middle of the band.
        fraction: Half-width as a fraction of ``center``, e.g. 0.3 for ±30 %.

    Returns:
        ``(low, high)``.
    """
    a, b = center * (1.0 - fraction), center * (1.0 + fraction)
    return (a, b) if a <= b else (b, a)
