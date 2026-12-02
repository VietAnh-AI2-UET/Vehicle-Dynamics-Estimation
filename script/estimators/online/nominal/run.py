"""Runs online (a): reads inputs, builds the prior, runs the EKF over the drive, writes outputs.

Passes data between modules and computes nothing itself.
"""

from dataclasses import dataclass
from pathlib import Path

from ..common import config as config_io
from . import inputs, writers
from .config import NominalOnlineConfig
from .ekf import CarEkf
from .inputs import MeasuredParams, OnlineLog
from .prior import NominalPrior, build_prior
from .trace import NominalSummary, NominalTrace, run_drive, summarise

DEFAULT_OUT_DIR = Path("data/online/nominal")


@dataclass
class NominalOnlineResult:
    """Everything online (a) produces for one drive.

    Attributes:
        prior: Fixed and start values used.
        config: Tuning used.
        trace: Per-sample history.
        summary: Final values, convergence, K_us.
    """

    prior: NominalPrior
    config: NominalOnlineConfig
    trace: NominalTrace
    summary: NominalSummary


def run(
    measured_path: Path,
    drive_paths: list[Path],
    nominal_set_path: Path | None = None,
    Cf0: float | None = None,
    Cr0: float | None = None,
    config_path: Path | None = None,
    out_dir: Path = DEFAULT_OUT_DIR,
    yaw_bias: float | None = None,
) -> list[Path]:
    """Runs online (a) end to end from files.

    Args:
        measured_path: Measured parameters csv (m, lf, lr, steering_ratio, optional Iz).
        drive_paths: Cleaned ego csv files, one per drive segment, in drive order.
        nominal_set_path: Offline (a) ``nominal-set.csv`` (source of Cf0, Cr0, Iz), or None.
        Cf0: Front stiffness prior by hand (overrides the nominal set).
        Cr0: Rear stiffness prior by hand (overrides the nominal set).
        config_path: JSON tuning overrides, or None for defaults.
        out_dir: Output folder.
        yaw_bias: Known yaw-rate sensor offset in rad/s, or None.

    Returns:
        Paths of the written files.
    """
    measured = inputs.load_measured(measured_path)
    nominal_set = inputs.load_nominal_set(nominal_set_path) if nominal_set_path else None
    prior = build_prior(measured, nominal_set, Cf0, Cr0)
    segments = [inputs.load_log(p) for p in drive_paths]
    result = identify(measured, prior, segments, config_io.load(NominalOnlineConfig, config_path), yaw_bias)
    return writers.write_all(out_dir, result)


def identify(
    measured: MeasuredParams,
    prior: NominalPrior,
    segments: list[OnlineLog],
    config: NominalOnlineConfig | None = None,
    yaw_bias: float | None = None,
) -> NominalOnlineResult:
    """Runs online (a) on data already in memory. The UI will call this.

    Args:
        measured: Measured parameters (kept for the signature the UI uses; the prior already holds them).
        prior: Prior from ``prior.build_prior``.
        segments: Drive segments in order (``inputs.from_table`` per cleaned table).
        config: Tuning, or None for defaults.
        yaw_bias: Known yaw-rate sensor offset in rad/s (e.g. M2 output), or None.

    Returns:
        Trace and summary.

    Raises:
        ValueError: If no segment is given.
    """
    if not segments:
        raise ValueError("no drive segment given")
    config = config or NominalOnlineConfig()
    trace = run_drive(CarEkf(prior, config, yaw_bias), segments)
    return NominalOnlineResult(prior=prior, config=config, trace=trace, summary=summarise(trace, prior, config))
