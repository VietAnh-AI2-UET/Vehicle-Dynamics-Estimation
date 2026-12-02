"""Runs the evaluation: load sim data, run every experiment, write tables, report and figures.

Passes data between modules and computes nothing itself.
"""

from pathlib import Path

from . import writers
from .data import load_sim
from .experiments import eps_experiments, nominal_experiments

DEFAULT_SIM_DIR = Path("data/sim")
DEFAULT_OUT_DIR = Path("data/online")


def run(sim_dir: Path = DEFAULT_SIM_DIR, out_dir: Path = DEFAULT_OUT_DIR) -> list[Path]:
    """Evaluates online (a) and (d) on every simulator scenario.

    Args:
        sim_dir: Simulator output folder (one sub-folder per scenario).
        out_dir: Output folder for tables, report and figures.

    Returns:
        Paths of the written files.
    """
    sim = load_sim(sim_dir)
    nominal = nominal_experiments(sim)
    eps = eps_experiments(sim)
    return writers.write_all(out_dir, sim, nominal, eps)
