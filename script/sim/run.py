"""Main loop. Passes data between the simulator modules and computes nothing itself."""

from pathlib import Path

from .config import ChangePoint, SimConfig, Vehicle
from .disturbance import Conditions
from .vehicle import State

DEFAULT_OUT_ROOT = Path("data/sim")


def run(config_path: Path, out_root: Path = DEFAULT_OUT_ROOT) -> list[Path]:
    """Runs one scenario end to end: read, simulate, make ego, write.

    Args:
        config_path: Path to ``<scenario>.yaml``.
        out_root: Folder that receives ``<scenario>/``.

    Returns:
        Paths of the written files.
    """
    # TODO: config.load_inputs → simulate → sensors.make_ego → writers.write_all
    written: list[Path] = []
    return written


def simulate(
    config: SimConfig, vehicle: Vehicle, change_points: list[ChangePoint]
) -> tuple[list[State], list[Conditions]]:
    """Steps the physics every ``dt`` from 0 to ``duration_s``.

    Each step: driver input (scenarios) → active conditions (disturbance)
    → next true state (vehicle).

    Args:
        config: Scenario config.
        vehicle: True vehicle.
        change_points: Disturbance change points.

    Returns:
        The true state and the active conditions at every step.
    """
    # TODO: loop over steps, keep every state and its conditions
    states: list[State] = []
    conditions: list[Conditions] = []
    return states, conditions
