"""Turns each sample into a point (a_lat, u) and decides if it may be used. Causal: only current and past samples."""

from dataclasses import dataclass

import numpy as np

from .config import EpsOnlineConfig
from .inputs import EpsOnlineLog

G = 9.81  # m/s²


@dataclass
class SamplePoints:
    """One point per sample.

    Attributes:
        a_lat: ``v·r − g·sin(roll)`` in m/s².
        u: Torque from ``lag`` seconds ago divided by ``t_max``.
        speed_ok: Speed gate passed.
        steady_ok: Steering-rate (quasi-steady) gate passed.
        driver_ok: Driver gate passed (no driver torque above the thresholds).
        accepted: Both gates passed and the lag history is available.
    """

    a_lat: np.ndarray
    u: np.ndarray
    speed_ok: np.ndarray
    steady_ok: np.ndarray
    driver_ok: np.ndarray
    accepted: np.ndarray


def sample_points(log: EpsOnlineLog, input_signal: str, config: EpsOnlineConfig, driver_gate: bool = True) -> SamplePoints:
    """Builds the point and gate flags of every sample of one segment.

    Args:
        log: Segment.
        input_signal: ``"T_req"`` or ``"T_EPS"``.
        config: Tuning.
        driver_gate: False switches the driver gate off (for the gate-effect study only).

    Returns:
        Points and flags.
    """
    roll = log.roll if log.roll is not None else np.zeros_like(log.t)
    a_lat = log.v * log.r - G * np.sin(roll)
    torque = log.T_req if input_signal == "T_req" else log.T_EPS
    dt = float(np.median(np.diff(log.t))) if len(log.t) > 1 else 0.01
    lag_n = int(round(config.lag / dt))
    u = np.full(len(log.t), np.nan)
    u[lag_n:] = torque[: len(torque) - lag_n] / config.t_max
    speed_ok = log.v >= config.v_min
    steady_ok = np.abs(log.delta_sw_dot) <= config.steer_rate_max
    driver_ok = np.abs(log.T_sens) <= config.t_sens_max
    if log.T_driver_ecu is not None:
        driver_ok &= np.abs(log.T_driver_ecu) <= config.t_driver_max
    if not driver_gate:
        driver_ok = np.ones_like(speed_ok)
    accepted = speed_ok & steady_ok & driver_ok & ~np.isnan(u)
    return SamplePoints(a_lat=a_lat, u=u, speed_ok=speed_ok, steady_ok=steady_ok, driver_ok=driver_ok, accepted=accepted)
