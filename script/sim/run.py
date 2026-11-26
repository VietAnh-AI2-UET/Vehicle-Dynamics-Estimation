"""Main loop. Passes data between the simulator modules and computes nothing itself."""

from pathlib import Path

from . import closed_loop, eps, sensors, writers
from . import config as config_io
from .config import CLOSED_LOOP_TYPES, ChangePoint, SimConfig, Vehicle
from .disturbance import Conditions, conditions_at
from .scenarios import driver_input
from .vehicle import State, initial_state, step

DEFAULT_OUT_ROOT = Path("data/sim")


def run(config_path: Path, out_root: Path = DEFAULT_OUT_ROOT, *, slow_inputs: bool = False) -> list[Path]:
    """Runs one scenario end to end: read, simulate, make ego, write.

    Args:
        config_path: Path to ``<scenario>.yaml``.
        out_root: Folder that receives ``<scenario>/``.

    Returns:
        Paths of the written files.
    """
    config, vehicle, change_points = config_io.load_inputs(Path(config_path))
    if slow_inputs and config.dt != .01:
        raise ValueError("slow inputs require the original 100 Hz simulator grid (dt: 0.01)")
    states, conditions = simulate(config, vehicle, change_points)
    ego = sensors.make_ego(states, conditions, config, vehicle)
    files = writers.write_all(Path(out_root) / config.name, config, vehicle, states, conditions, ego)
    if slow_inputs:
        from .slow_inputs import write_companions

        files.extend(write_companions(files[0], config, vehicle, states, conditions))
    return files


def simulate(
    config: SimConfig, vehicle: Vehicle, change_points: list[ChangePoint]
) -> tuple[list[State], list[Conditions]]:
    """Steps the physics every ``dt`` from 0 to ``duration_s``.

    Each step: driver input (scenarios) → active conditions (disturbance)
    → next true state (vehicle). Then the hands-off EPS torque (eps).
    Closed-loop scenarios go to ``closed_loop.simulate`` instead.

    Args:
        config: Scenario config.
        vehicle: True vehicle.
        change_points: Disturbance change points.

    Returns:
        The true state and the active conditions at every step.
    """
    if config.scenario.type in CLOSED_LOOP_TYPES:
        return closed_loop.simulate(config, vehicle, change_points)
    n_steps = int(round(config.duration_s / config.dt))
    state = initial_state(config)
    states: list[State] = []
    conditions: list[Conditions] = []
    for k in range(n_steps + 1):
        state.t = k * config.dt  # exact grid, no float drift
        active = conditions_at(change_points, state.t)
        states.append(state)
        conditions.append(active)
        if k < n_steps:
            state = step(state, driver_input(config, vehicle, state), active, vehicle, config.dt)
    return eps.fill_hands_off(states, vehicle, config.dt), conditions
