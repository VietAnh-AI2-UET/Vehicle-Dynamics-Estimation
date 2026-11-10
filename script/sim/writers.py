"""Builds the gt and sim-truth tables and writes all 5 output files.

This is the only module that writes files. Column names for ego and gt
match ``data/motion-signal-list.csv`` exactly.
"""

from pathlib import Path

import numpy as np

from .config import SimConfig, Vehicle
from .disturbance import Conditions
from .vehicle import State

# Internal ego key → (real column name, factor from SI to the real unit).
EGO_COLUMNS: dict[str, tuple[str, float]] = {
    # TODO: fill all 42 entries, e.g. "v": ("Vehicle speed", 3.6)
}

# Internal gt key → (real column name, factor from SI to the real unit).
GT_COLUMNS: dict[str, tuple[str, float]] = {
    # TODO: fill all 19 entries, e.g. "yaw_rate": ("Ego yaw rate", 180 / pi)
}


def write_all(
    out_dir: Path,
    config: SimConfig,
    vehicle: Vehicle,
    states: list[State],
    conditions: list[Conditions],
    ego: dict[str, np.ndarray],
) -> list[Path]:
    """Builds every table and writes the 5 output files.

    Args:
        out_dir: Output folder, e.g. ``data/sim/circle``.
        config: Scenario config (name, outputs).
        vehicle: True vehicle.
        states: True state at every step.
        conditions: Conditions at every step.
        ego: Ego signals from ``sensors.make_ego``, SI units.

    Returns:
        Paths of the written files.
    """
    # TODO: build tables, create out_dir, write <name>-ego/gt/sim-truth and the 2 vehicle files
    written: list[Path] = []
    return written


def format_ego(ego: dict[str, np.ndarray], states: list[State]) -> dict[str, np.ndarray]:
    """Renames ego signals to the real names and converts them to real units.

    Args:
        ego: Ego signals keyed by internal name, SI units.
        states: True states, used for the ``t`` column.

    Returns:
        ``t`` + 42 columns with real names and units.
    """
    # TODO: apply EGO_COLUMNS, prepend t
    return {}


def build_gt(states: list[State], conditions: list[Conditions], dt: float) -> dict[str, np.ndarray]:
    """Builds the gt table: what the reference instrument measures, no noise.

    Args:
        states: True state at every step.
        conditions: Conditions at every step (bank, grade for roll / pitch).
        dt: Step in s, for the derivative columns.

    Returns:
        ``t`` + 19 columns with real names and units.
    """
    # TODO: read the 19 signals from the states, apply GT_COLUMNS
    return {}


def build_sim_truth(states: list[State], conditions: list[Conditions]) -> dict[str, np.ndarray]:
    """Builds the sim-truth table: the answers for scoring, SI units.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.

    Returns:
        ``t`` + ``beta_ref``, ``vy_ref``, ``bank_ref``, ``grade_ref``,
        ``b_r_ref``, ``b_ax_ref``, ``b_ay_ref``.
    """
    # TODO: beta = atan(vy / vx); copy bank, grade, biases from conditions
    return {}


def split_vehicle(vehicle: Vehicle) -> tuple[dict[str, float], dict[str, float]]:
    """Cuts the true vehicle into the measured and reference parameter sets.

    Args:
        vehicle: True vehicle.

    Returns:
        ``(measured, reference)``: ``m``, ``lf``, ``lr``, ``steering_ratio``
        and ``Cf0``, ``Cr0``, ``Iz``, ``K_us``.
    """
    # TODO: pick fields; K_us from vehicle.understeer_gradient
    return {}, {}


def _write_table(table: dict[str, np.ndarray], path: Path) -> None:
    """Writes a time-series table to csv. Names with commas are quoted.

    Args:
        table: Columns keyed by name, all the same length.
        path: Output file.
    """
    # TODO: csv.writer with QUOTE_MINIMAL, header row then one row per step
    return None


def _write_parameters(params: dict[str, float], path: Path) -> None:
    """Writes a parameter file with columns ``parameter``, ``value``, ``source``.

    Args:
        params: Parameter name → value.
        path: Output file.
    """
    # TODO: one row per parameter, source = "simulator"
    return None
