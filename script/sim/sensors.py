"""True states to ego signals: bias, gravity leak, noise, 50/25 Hz hold.

This is the only module that uses the random generator (FR-S5).
Signals are returned in SI with short internal keys; ``writers.py`` renames
them and converts units. Road slope is kept as rise / run (``tan(grade)``).

Order: noise-free base signals → noise → signals derived from the noisy ones
(wheel angular speeds, motor speed, filtered IMU) → sample and hold.
"""

import numpy as np

from .config import CLOSED_LOOP_TYPES, SimConfig, Vehicle
from .disturbance import Conditions
from .vehicle import G, State

# Cut-off of the ECU "filtered" IMU signals.
FILTER_CUTOFF_HZ = 2.0
# Below this speed the Standstill flag is set.
STANDSTILL_SPEED = 0.1  # m/s

WHEELS: tuple[str, ...] = ("fl", "fr", "rl", "rr")

# Real update rate of every signal slower than the 100 Hz grid.
RATE_HZ: dict[str, float] = {
    "v": 50, **{f"ws_{w}": 50 for w in WHEELS}, **{f"w_{w}": 50 for w in WHEELS},
    "odometer": 50, **{f"cnt_{w}": 50 for w in WHEELS}, **{f"dir_{w}": 50 for w in WHEELS},
    "standstill": 50, "road_slope": 50, "driver_steer_torque": 50, "steer_motor_torque": 50,
    "brake_pedal": 50, "brake_travel": 50, "friction_brake_torque": 25, "master_cyl_pressure": 50,
    **{f"bp_{w}": 50 for w in WHEELS},
}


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
    rng = np.random.default_rng(config.seed)
    dt = config.dt
    ego = {
        **_wheel_signals(states, vehicle, dt),
        **_imu_signals(states, conditions, dt),
        **_chassis_signals(states, conditions, dt, closed_loop=config.scenario.type in CLOSED_LOOP_TYPES),
    }
    ego = _add_noise(ego, config, rng)
    ego.update(_derived_signals(ego, vehicle, dt))
    return {key: _sample_and_hold(sig, dt, RATE_HZ[key]) if key in RATE_HZ else sig for key, sig in ego.items()}


def _wheel_signals(states: list[State], vehicle: Vehicle, dt: float) -> dict[str, np.ndarray]:
    """Vehicle and wheel speeds, odometer, counters, directions, standstill.

    Wheel angular speeds and motor speed are made from the noisy wheel
    speeds afterwards, in ``_derived_signals``.

    Args:
        states: True state at every step.
        vehicle: True vehicle.
        dt: Step in s.

    Returns:
        Ego columns #1–5 and #11–20, noise free.
    """
    v = _array(states, "vx")
    r = _array(states, "r")
    half = r * vehicle.track / 2
    out = {"v": v}
    for w in WHEELS:
        speed = v - half if w.endswith("l") else v + half
        out[f"ws_{w}"] = speed
    out["odometer"] = _integrate(v, dt)
    for w in WHEELS:
        out[f"cnt_{w}"] = np.floor(_integrate(out[f"ws_{w}"], dt) / (2 * np.pi * vehicle.wheel_radius))
        out[f"dir_{w}"] = np.ones_like(v)  # 1 = forward
    out["standstill"] = (v < STANDSTILL_SPEED).astype(float)
    return out


def _imu_signals(states: list[State], conditions: list[Conditions], dt: float) -> dict[str, np.ndarray]:
    """Raw ``a_x``, ``a_y`` and yaw rate, with bias and gravity leak.

    The filtered versions are made from the noisy raw signals afterwards,
    in ``_derived_signals``.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.
        dt: Step in s.

    Returns:
        Ego columns #21, #23, #25, noise free.
    """
    grade = _array(conditions, "grade")
    bank = _array(conditions, "bank")
    return {
        "ax_raw": _array(states, "ax") + G * np.sin(grade) + _array(conditions, "b_ax"),
        "ay_raw": _array(states, "ay") + G * np.sin(bank) + _array(conditions, "b_ay"),
        "r_raw": _array(states, "r") + _array(conditions, "b_r"),
    }


def _chassis_signals(
    states: list[State], conditions: list[Conditions], dt: float, *, closed_loop: bool
) -> dict[str, np.ndarray]:
    """Road slope, steering, pedals, motor torque and brake signals.

    Steering torques come from the states. Open loop is hands off, so the
    torsion bar torque is 0 and ``T_EPS`` makes all the column torque.
    ECU driver torque is the torsion bar torque alone (no wheel inertia,
    damping or friction), so it is a baseline, not the truth. Brakes are 0.

    Args:
        states: True state at every step.
        conditions: Conditions at every step.
        dt: Step in s.
        closed_loop: Export the instantaneous speed of the dynamic handwheel.

    Returns:
        Ego columns #27–42.
    """
    swa = _array(states, "theta_sw")
    swa_speed = _array(states, "omega_sw") if closed_loop else _derivative(swa, dt)
    T_sens = _array(states, "T_sens")
    zeros = np.zeros_like(swa)
    return {
        "road_slope": np.tan(_array(conditions, "grade")),
        "swa": swa,
        "swa_speed": swa_speed,
        "steer_torque": T_sens,
        "driver_steer_torque": T_sens.copy(),
        "steer_motor_torque": _array(states, "T_EPS"),
        "accel_pedal": _array(states, "accel_pedal"),
        "brake_pedal": zeros,
        "brake_travel": zeros.copy(),
        "motor_torque": _array(states, "motor_torque"),
        "friction_brake_torque": zeros.copy(),
        "master_cyl_pressure": zeros.copy(),
        **{f"bp_{w}": zeros.copy() for w in WHEELS},
    }


def _derived_signals(ego: dict[str, np.ndarray], vehicle: Vehicle, dt: float) -> dict[str, np.ndarray]:
    """Signals the ECU computes from other (already noisy) signals.

    Args:
        ego: Noisy base signals.
        vehicle: True vehicle (wheel radius, gear ratio).
        dt: Step in s.

    Returns:
        Ego columns #6–10 (wheel angular speeds, motor speed in rad/s) and
        #22, #24, #26 (filtered IMU).
    """
    out = {f"w_{w}": ego[f"ws_{w}"] / vehicle.wheel_radius for w in WHEELS}
    out["motor_speed"] = 0.5 * (out["w_fl"] + out["w_fr"]) * vehicle.gear_ratio
    for key in ("ax", "ay", "r"):
        out[f"{key}_filt"] = _low_pass(ego[f"{key}_raw"], dt, FILTER_CUTOFF_HZ)
    return out


def _add_noise(signals: dict[str, np.ndarray], config: SimConfig, rng: np.random.Generator) -> dict[str, np.ndarray]:
    """Adds Gaussian noise from ``config.sensors.noise_std`` to the noisy signals.

    Every speed sensor gets its own independent noise.

    Args:
        signals: Noise-free ego signals.
        config: Scenario config (noise std, road slope error).
        rng: Seeded random generator.

    Returns:
        The same signals with noise added.
    """
    std = config.sensors.noise_std
    std_si = {
        "v": std["speed_kmh"] / 3.6,
        **{f"ws_{w}": std["speed_kmh"] / 3.6 for w in WHEELS},
        "ax_raw": std["ax"],
        "ay_raw": std["ay"],
        "r_raw": np.radians(std["yaw_rate_degs"]),
        "swa": np.radians(std["swa_deg"]),
        "steer_torque": std["torque_Nm"],
        "steer_motor_torque": std["torque_Nm"],
        "road_slope": config.sensors.road_slope_error_pct / 100.0,
    }
    out = dict(signals)
    for key, sigma in std_si.items():  # fixed order → same draws for the same seed
        out[key] = signals[key] + rng.normal(0.0, sigma, len(signals[key]))
    return out


def _sample_and_hold(signal: np.ndarray, dt: float, rate_hz: float) -> np.ndarray:
    """Updates the signal at ``rate_hz`` and holds it in between, on the 100 Hz grid.

    Args:
        signal: Signal on the simulation grid.
        dt: Step in s.
        rate_hz: Real sensor rate (50 or 25 Hz).

    Returns:
        Held signal, same length as ``signal``.
    """
    every = max(1, int(round(1.0 / (rate_hz * dt))))
    index = (np.arange(len(signal)) // every) * every
    return signal[index]


def _low_pass(signal: np.ndarray, dt: float, cutoff_hz: float) -> np.ndarray:
    """First-order low-pass filter (ECU "filtered" signals).

    Args:
        signal: Raw signal.
        dt: Step in s.
        cutoff_hz: Cut-off frequency in Hz.

    Returns:
        Filtered signal, same length as ``signal``.
    """
    a = 1.0 - np.exp(-2 * np.pi * cutoff_hz * dt)
    out = np.empty_like(signal)
    y = signal[0]
    for k, x in enumerate(signal):
        y += a * (x - y)
        out[k] = y
    return out


def _integrate(signal: np.ndarray, dt: float) -> np.ndarray:
    """Cumulative integral, starting at 0.

    Args:
        signal: Signal to integrate.
        dt: Step in s.

    Returns:
        Integrated signal, same length as ``signal``.
    """
    return np.concatenate([[0.0], np.cumsum(signal[:-1]) * dt])


def _derivative(signal: np.ndarray, dt: float) -> np.ndarray:
    """Finite-difference derivative.

    Args:
        signal: Signal to differentiate.
        dt: Step in s.

    Returns:
        Derivative, same length as ``signal``.
    """
    if len(signal) < 2:
        return np.zeros_like(signal)
    return np.gradient(signal, dt)


def _array(items: list, name: str) -> np.ndarray:
    """One attribute of every state or condition, as an array.

    Args:
        items: States or conditions.
        name: Attribute name.

    Returns:
        The attribute at every step.
    """
    return np.array([getattr(item, name) for item in items], dtype=float)
