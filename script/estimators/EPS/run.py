"""Runs (d): reads logs, fits the column, measures the actuator limits, writes outputs.

Passes data between modules and computes nothing itself.
"""

from dataclasses import dataclass, field
from pathlib import Path

from . import inputs, writers
from .actuator import ActuatorLimits, measure_limits
from .column import Prediction, simulate
from .fit import ColumnFit, fit_column
from .inputs import EpsLog

DEFAULT_OUT_DIR = Path("data/eps")


@dataclass
class EpsResult:
    """Everything (d) produces in one run.

    Attributes:
        input_signal: ``"T_req"`` or ``"T_EPS"``, the torque that drove the fit.
        column: Column fit: ``J_c``, ``B_c``, ``k_tb``, ``T_fric``, ``tau_d``.
        limits: ``f_bw``, ``delta_rate``.
        predictions: Model output per log, keyed by manoeuvre name.
    """

    input_signal: str
    column: ColumnFit
    limits: ActuatorLimits
    predictions: dict[str, Prediction] = field(default_factory=dict)


def run(
    step_path: Path | None = None,
    sweep_path: Path | None = None,
    ramp_path: Path | None = None,
    out_dir: Path = DEFAULT_OUT_DIR,
) -> list[Path]:
    """Runs (d) end to end from files: read, identify, write.

    Args:
        step_path: Cleaned step ego csv, or None.
        sweep_path: Cleaned sine-sweep ego csv, or None.
        ramp_path: Cleaned slow-ramp ego csv, or None.
        out_dir: Output folder.

    Returns:
        Paths of the written files.
    """
    result = identify(
        step=inputs.load_log(step_path, "step"),
        sweep=inputs.load_log(sweep_path, "sweep"),
        ramp=inputs.load_log(ramp_path, "ramp"),
    )
    return writers.write_all(out_dir, result)


def identify(
    step: EpsLog | None = None,
    sweep: EpsLog | None = None,
    ramp: EpsLog | None = None,
) -> EpsResult:
    """Runs (d) on logs already in memory. The UI calls this directly.

    Args:
        step: Step log, or None.
        sweep: Sine-sweep log, or None.
        ramp: Slow-ramp log, or None.

    Returns:
        Column fit, actuator limits and predictions.

    Raises:
        ValueError: If no log is given.
    """
    logs = [log for log in (step, sweep, ramp) if log is not None]
    if not logs:
        raise ValueError("no EPS log given: need at least one of step, sweep, ramp")
    input_signal = inputs.input_signal(logs)
    column = fit_column(logs, input_signal)
    return EpsResult(
        input_signal=input_signal,
        column=column,
        limits=measure_limits(sweep, logs, input_signal),
        predictions={log.name: simulate(column.params, log, input_signal) for log in logs},
    )
