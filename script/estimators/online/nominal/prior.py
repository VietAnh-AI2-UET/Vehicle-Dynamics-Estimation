"""Collects the fixed values and start values the EKF needs, with a fallback chain for Iz."""

from dataclasses import dataclass, field

from .inputs import MeasuredParams


@dataclass
class NominalPrior:
    """Fixed and start values for online (a).

    Attributes:
        m: Mass in kg (fixed).
        lf: CoG to front axle in m (fixed).
        lr: CoG to rear axle in m (fixed).
        i_s0: Measured steering ratio, start value of i_s.
        Iz: Yaw inertia in kg·m² (fixed).
        Cf0: Front cornering stiffness prior in N/rad. Online Cf = k · Cf0.
        Cr0: Rear cornering stiffness prior in N/rad. Online Cr = k · Cr0.
        Iz_source: ``"measured"``, ``"nominal-set"`` or ``"m·lf·lr"``.
        warnings: Notes for the summary file.
    """

    m: float
    lf: float
    lr: float
    i_s0: float
    Iz: float
    Cf0: float
    Cr0: float
    Iz_source: str = "measured"
    warnings: list[str] = field(default_factory=list)


def build_prior(
    measured: MeasuredParams,
    nominal_set: dict[str, float] | None = None,
    Cf0: float | None = None,
    Cr0: float | None = None,
) -> NominalPrior:
    """Picks every prior value from the best source available.

    Iz: measured file, else offline nominal set, else ``m·lf·lr`` with a warning.
    Cf0, Cr0: given by hand, else offline nominal set.

    Args:
        measured: Measured parameters (m, lf, lr, i_s0, optional Iz).
        nominal_set: Offline (a) ``nominal-set.csv`` values, or None.
        Cf0: Front stiffness prior by hand, overrides the nominal set.
        Cr0: Rear stiffness prior by hand, overrides the nominal set.

    Returns:
        The prior.

    Raises:
        ValueError: If Cf0 or Cr0 has no source.
    """
    nominal_set = nominal_set or {}
    warnings = []
    Cf0 = Cf0 if Cf0 is not None else nominal_set.get("Cf0")
    Cr0 = Cr0 if Cr0 is not None else nominal_set.get("Cr0")
    if Cf0 is None or Cr0 is None:
        raise ValueError("no Cf0/Cr0 prior: give nominal-set.csv from offline (a) or set them by hand")
    if measured.Iz is not None:
        Iz, source = measured.Iz, "measured"
    elif "Iz" in nominal_set:
        Iz, source = nominal_set["Iz"], "nominal-set"
    else:
        Iz, source = measured.m * measured.lf * measured.lr, "m·lf·lr"
        warnings.append("Iz not measured or identified: using the rough guess m·lf·lr")
    return NominalPrior(
        m=measured.m, lf=measured.lf, lr=measured.lr, i_s0=measured.steering_ratio,
        Iz=Iz, Cf0=Cf0, Cr0=Cr0, Iz_source=source, warnings=warnings,
    )
