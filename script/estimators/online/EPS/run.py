"""Runs online (d): batch prior from ISO logs and/or the online fit over a drive, then writes outputs.

Passes data between modules and computes nothing itself.
"""

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from ..common import config as config_io
from . import inputs, writers
from .config import EpsOnlineConfig
from .inputs import EpsOnlineLog
from .learner import EpsTrace, LatPrior, run_drive
from .prior import PriorFit, fit_prior

DEFAULT_OUT_DIR = Path("data/online/eps")


@dataclass
class EpsOnlineResult:
    """Everything one online (d) drive produces.

    Attributes:
        input_signal: Torque used, ``"T_req"`` or ``"T_EPS"``.
        prior: Offline values used (start + sanity band).
        config: Tuning used.
        trace: Per-sample history and accepted points.
        t_first_fit: Drive time of the first valid fit, or None.
        warnings: Notes for the summary (missing T_req, missing roll).
    """

    input_signal: str
    prior: LatPrior
    config: EpsOnlineConfig
    trace: EpsTrace
    t_first_fit: float | None
    warnings: list[str] = field(default_factory=list)


def run(
    drive_paths: list[Path] | None = None,
    step_path: Path | None = None,
    sweep_path: Path | None = None,
    ramp_path: Path | None = None,
    prior_path: Path | None = None,
    config_path: Path | None = None,
    out_dir: Path = DEFAULT_OUT_DIR,
) -> list[Path]:
    """Runs online (d) from files.

    ISO logs given → batch prior, written to ``online-eps-prior.csv``.
    Drive given → online fit, using that prior (or the one from ``prior_path``).

    Args:
        drive_paths: Cleaned ego csv per drive segment, in order, or None.
        step_path: Cleaned step ego csv for the batch prior, or None.
        sweep_path: Cleaned sine-sweep ego csv, or None.
        ramp_path: Cleaned slow-ramp ego csv, or None.
        prior_path: Earlier ``online-eps-prior.csv``, used when no ISO log is given.
        config_path: JSON tuning overrides, or None.
        out_dir: Output folder.

    Returns:
        Paths of the written files.

    Raises:
        ValueError: If neither a drive nor an ISO log is given.
    """
    config = config_io.load(EpsOnlineConfig, config_path)
    iso = [inputs.load_log(p) for p in (step_path, sweep_path, ramp_path) if p is not None]
    if not drive_paths and not iso:
        raise ValueError("nothing to do: give --drive and/or ISO logs (--step, --sweep, --ramp)")
    written = []
    prior = LatPrior()
    if iso:
        prior_fit = identify_prior(iso, config)
        written += writers.write_prior(out_dir, prior_fit)
        prior = prior_fit.prior
    elif prior_path is not None:
        values = inputs.load_prior(prior_path)
        prior = LatPrior(K_lat0=values.get("K_lat0"), u_fr0=values.get("u_fr0"))
    if drive_paths:
        segments = [inputs.load_log(p) for p in drive_paths]
        written += writers.write_all(out_dir, identify(segments, prior, config))
    return written


def identify_prior(logs: list[EpsOnlineLog], config: EpsOnlineConfig | None = None) -> PriorFit:
    """Batch K_lat0, u_fr0 from ISO logs in memory.

    Args:
        logs: ISO test logs (step, sweep, ramp — any subset).
        config: Tuning, or None for defaults.

    Returns:
        The batch fit.
    """
    config = config or EpsOnlineConfig()
    return fit_prior(logs, inputs.input_signal(logs), config)


def identify(
    segments: list[EpsOnlineLog],
    prior: LatPrior | None = None,
    config: EpsOnlineConfig | None = None,
    driver_gate: bool = True,
) -> EpsOnlineResult:
    """Runs online (d) on a drive already in memory. The UI will call this.

    Args:
        segments: Drive segments in order (``inputs.from_table`` per cleaned table).
        prior: Offline values, or None (no start value, no sanity band).
        config: Tuning, or None for defaults.
        driver_gate: False disables the driver gate (study only).

    Returns:
        Trace, first-fit time and warnings.

    Raises:
        ValueError: If no segment is given.
    """
    if not segments:
        raise ValueError("no drive segment given")
    config = config or EpsOnlineConfig()
    prior = prior or LatPrior()
    signal = inputs.input_signal(segments)
    trace = run_drive(segments, signal, prior, config, driver_gate)
    fitted = np.flatnonzero(trace.columns["fitted"] > 0)
    warnings = []
    if signal == "T_EPS":
        warnings.append("no T_req in the log: u uses motor torque T_EPS, so K_lat does not cover the controller's own path")
    if any(s.roll is None for s in segments):
        warnings.append("no roll in the log: a_lat assumes a flat road")
    return EpsOnlineResult(
        input_signal=signal, prior=prior, config=config, trace=trace,
        t_first_fit=float(trace.columns["t"][fitted[0]]) if len(fitted) else None, warnings=warnings,
    )
