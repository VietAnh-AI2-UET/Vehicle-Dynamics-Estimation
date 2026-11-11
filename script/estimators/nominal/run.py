"""Runs (a): reads inputs, runs the circle and transient fits, builds the nominal set, writes outputs.

Passes data between modules and computes nothing itself.
"""

from dataclasses import dataclass, field
from pathlib import Path

from .bicycle import BicycleParams, Prediction
from .circle import CircleResult
from .inputs import EgoLog, MeasuredParams
from .transient import TransientResult

DEFAULT_OUT_DIR = Path("data/nominal")


@dataclass
class NominalSet:
    """The nominal parameters (FR-A3). None means the logs given cannot produce it.

    Attributes:
        Cf0: Front cornering stiffness in N/rad.
        Cr0: Rear cornering stiffness in N/rad.
        K_us: Understeer gradient in rad/(m/s²).
        Iz: Yaw inertia in kg·m².
        Iz_measured: True when ``Iz`` came from the measured file.
    """

    Cf0: float | None = None
    Cr0: float | None = None
    K_us: float | None = None
    Iz: float | None = None
    Iz_measured: bool = False


@dataclass
class NominalResult:
    """Everything (a) produces in one run.

    Attributes:
        measured: Measured parameters, passed through for the tab (a) table.
        nominal: The nominal set.
        circle: Circle fit, or None when no circle log was given.
        transient: Transient fit, or None when no step / sweep log was given.
        predictions: Model output per log, keyed by manoeuvre name.
    """

    measured: MeasuredParams
    nominal: NominalSet
    circle: CircleResult | None = None
    transient: TransientResult | None = None
    predictions: dict[str, Prediction] = field(default_factory=dict)


def run(
    measured_path: Path,
    circle_path: Path | None = None,
    step_path: Path | None = None,
    sweep_path: Path | None = None,
    out_dir: Path = DEFAULT_OUT_DIR,
) -> list[Path]:
    """Runs (a) end to end from files: read, identify, write.

    Args:
        measured_path: Measured parameters csv (required).
        circle_path: Cleaned circle ego csv, or None.
        step_path: Cleaned step-steer ego csv, or None.
        sweep_path: Cleaned sine-sweep ego csv, or None.
        out_dir: Output folder.

    Returns:
        Paths of the written files.
    """
    # TODO: inputs.load_measured / load_log → identify → writers.write_all
    written: list[Path] = []
    return written


def identify(
    measured: MeasuredParams,
    circle: EgoLog | None = None,
    step: EgoLog | None = None,
    sweep: EgoLog | None = None,
) -> NominalResult:
    """Runs (a) on objects already in memory. The UI calls this directly.

    Args:
        measured: Measured parameters.
        circle: Circle log, or None.
        step: Step-steer log, or None.
        sweep: Sine-sweep log, or None.

    Returns:
        The nominal set, the fit results and the predictions.

    Raises:
        ValueError: If no manoeuvre log is given.
    """
    # TODO: fit_circle if circle; fit_transient if step or sweep; _build_nominal_set; _predict_all
    return NominalResult(measured=measured, nominal=NominalSet())


def _build_nominal_set(
    measured: MeasuredParams, circle: CircleResult | None, transient: TransientResult | None
) -> NominalSet:
    """Picks each nominal value from the fit that can provide it.

    ``K_us`` comes from the circle when given, otherwise from ``Cf0``, ``Cr0``.
    ``Iz`` comes from the measured file when given, otherwise from the transient fit.

    Args:
        measured: Measured parameters.
        circle: Circle fit, or None.
        transient: Transient fit, or None.

    Returns:
        The nominal set, with None for values no fit could give.
    """
    # TODO: choose values as described above
    return NominalSet()


def _to_bicycle_params(measured: MeasuredParams, nominal: NominalSet) -> BicycleParams | None:
    """Combines measured and nominal values into a full bicycle parameter set.

    Args:
        measured: Measured parameters.
        nominal: Nominal set.

    Returns:
        The parameters, or None when ``Cf0``, ``Cr0`` or ``Iz`` is missing.
    """
    # TODO: return None if any needed value is None
    return None


def _predict_all(params: BicycleParams | None, logs: list[EgoLog]) -> dict[str, Prediction]:
    """Runs the final model on every given log, for the output-error panel.

    Args:
        params: Full bicycle parameters, or None (then no predictions).
        logs: Every manoeuvre log given.

    Returns:
        Prediction per log, keyed by manoeuvre name.
    """
    # TODO: {log.name: bicycle.simulate(params, log) for log in logs}
    return {}
