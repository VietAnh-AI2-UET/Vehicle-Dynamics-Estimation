"""Loads every simulator scenario through the Log Loader, plus the truth used for scoring only."""

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from ....log_loader.run import load
from ...nominal.inputs import MeasuredParams, load_measured

SCENARIOS: tuple[str, ...] = ("straight", "circle", "step_steer", "sine_sweep", "slow_ramp", "lane_keep", "driver_override")


@dataclass
class SimData:
    """Cleaned ego tables (estimator input) and truth (scoring only).

    Attributes:
        ego: Scenario → cleaned ego table.
        refs: Scenario → reference columns (scoring only).
        measured: Measured parameters (the steering ratio is also the true i_s).
        truth: True ``Cf0``, ``Cr0``, ``Iz``, ``K_us``, ``steering_ratio``, ``delta_off`` from
            ``vehicle-reference.csv`` (scoring only).
    """

    ego: dict[str, dict[str, np.ndarray]]
    refs: dict[str, dict[str, np.ndarray]]
    measured: MeasuredParams
    truth: dict[str, float]


def load_sim(sim_dir: Path) -> SimData:
    """Cleans every scenario found in ``sim_dir`` (ego + gt + sim truth).

    Args:
        sim_dir: Folder with one sub-folder per scenario, e.g. ``data/sim``.

    Returns:
        The data.
    """
    sim_dir = Path(sim_dir)
    ego, refs = {}, {}
    for s in SCENARIOS:
        d = sim_dir / s
        if not (d / f"{s}-ego.csv").exists():
            continue
        log = load(d / f"{s}-ego.csv", d / f"{s}-gt.csv", d / f"{s}-sim-truth.csv")
        ego[s], refs[s] = log.ego, log.refs
    first = next(iter(ego))
    measured = load_measured(sim_dir / first / "vehicle-measured.csv")
    with (sim_dir / first / "vehicle-reference.csv").open(newline="") as f:
        truth = {r["parameter"]: float(r["value"]) for r in csv.DictReader(f)}
    return SimData(ego=ego, refs=refs, measured=measured, truth=truth)
