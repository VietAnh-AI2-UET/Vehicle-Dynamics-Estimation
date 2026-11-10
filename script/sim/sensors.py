"""True states to ego signals: bias, gravity leak, noise, 50/25 Hz hold.

This is the only module that uses the random generator (FR-S5).
Signals are returned in SI with short internal keys; ``writers.py`` renames
them and converts units.
"""

import numpy as np

from .config import SimConfig, Vehicle
from .disturbance import Conditions
from .vehicle import State


def make_ego(
    states: list[State], conditions: list[Conditions], config: SimConfig, vehicle: Vehicle
) -> dict[str, np.ndarray]:
    """Builds the ego table from all true states.

    Args:
        states: True state at every step.
        conditions: Conditions at every step (same length as ``states``).
        config: Scenario config (seed, noise, dt).
        vehicle: True vehicle (track, wheel radius, gear ratio).

    Returns:
        Ego signals keyed by internal name, one array per signal, on the
        100 Hz grid, in SI units.
    """
    # TODO: rng = np.random.default_rng(config.seed); merge the signal groups below
    ego: dict[str, np.ndarray] = {}
    return ego


def _wheel_signals(states: list[State], vehicle: Vehicle, dt: float) -> dict[str, np.ndarray]:
    """Vehicle and wheel speeds, angular speeds, motor speed, odometer, counters, directions, standstill.

    Args:
        states: True state at every step.
        vehicle: True vehicle.
        dt: Step in s.

    Returns:
        Ego columns #1–20, noise free.
    """
    # TODO: v ± r·track/2, / wheel_radius, × gear_ratio, integrals, v < 0.1 m/s
    return {}


def _imu_signals(states: list[State], conditions: list[Conditions], dt: float) -> dict[str, np.ndarray]:
    """Raw and filtered ``a_x``, ``a_y`` and yaw rate, with bias and gravity leak.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.
        dt: Step in s.

    Returns:
        Ego columns #21–26, noise free.
    """
    # TODO: true + g·sin(grade or bank) + bias; filtered = _low_pass(raw)
    return {}


def _chassis_signals(states: list[State], conditions: list[Conditions], dt: float) -> dict[str, np.ndarray]:
    """Road slope, steering, pedals, motor torque and brake signals.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.
        dt: Step in s.

    Returns:
        Ego columns #27–42. Steering torques are NaN in Week 1, brakes are 0.
    """
    # TODO: road slope, δ_sw and its derivative, pedal, torque, NaN / 0 columns
    return {}


def _add_noise(signals: dict[str, np.ndarray], config: SimConfig, rng: np.random.Generator) -> dict[str, np.ndarray]:
    """Adds Gaussian noise from ``config.sensors.noise_std`` to the noisy signals.

    Args:
        signals: Noise-free ego signals.
        config: Scenario config (noise std, road slope error).
        rng: Seeded random generator.

    Returns:
        The same signals with noise added.
    """
    # TODO: convert each std to SI, add rng.normal(0, std, n) to the matching keys
    return signals


def _sample_and_hold(signal: np.ndarray, dt: float, rate_hz: float) -> np.ndarray:
    """Updates the signal at ``rate_hz`` and holds it in between, on the 100 Hz grid.

    Args:
        signal: Signal on the simulation grid.
        dt: Step in s.
        rate_hz: Real sensor rate (50 or 25 Hz).

    Returns:
        Held signal, same length as ``signal``.
    """
    # TODO: keep every (1 / rate_hz / dt)-th sample and repeat it
    return signal


def _low_pass(signal: np.ndarray, dt: float, cutoff_hz: float) -> np.ndarray:
    """First-order low-pass filter (ECU "filtered" signals).

    Args:
        signal: Raw signal.
        dt: Step in s.
        cutoff_hz: Cut-off frequency in Hz.

    Returns:
        Filtered signal, same length as ``signal``.
    """
    # TODO: y[k] = y[k-1] + a·(x[k] - y[k-1])
    return signal


def _integrate(signal: np.ndarray, dt: float) -> np.ndarray:
    """Cumulative integral, starting at 0.

    Args:
        signal: Signal to integrate.
        dt: Step in s.

    Returns:
        Integrated signal, same length as ``signal``.
    """
    # TODO: cumulative sum × dt
    return signal


def _derivative(signal: np.ndarray, dt: float) -> np.ndarray:
    """Finite-difference derivative.

    Args:
        signal: Signal to differentiate.
        dt: Step in s.

    Returns:
        Derivative, same length as ``signal``.
    """
    # TODO: np.gradient(signal, dt)
    return signal
