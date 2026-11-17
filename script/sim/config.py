"""Reads <scenario>.yaml, vehicle-true.csv and <scenario>-disturbance.csv.

This is the only module that reads files. It turns them into plain Python
objects and fails loudly when a required field is missing.
"""

import csv
from dataclasses import dataclass, fields
from pathlib import Path

import yaml

# Scenario types this simulator can drive.
SCENARIO_TYPES: tuple[str, ...] = ("straight", "circle", "step_steer", "sine_sweep", "slow_ramp")

# Extra scenario keys each type needs, on top of type and the speeds.
SCENARIO_KEYS: dict[str, tuple[str, ...]] = {
    "straight": (),
    "circle": ("radius_m",),
    "step_steer": ("ay_target", "t_start", "rate_degs", "hold_s"),
    "sine_sweep": ("ay_target", "t_start", "f_start_hz", "f_end_hz"),
    "slow_ramp": ("amplitude_deg", "rate_degs", "t_start"),
}

# Open-loop scenarios: steering is a function of time only.
OPEN_LOOP_TYPES: tuple[str, ...] = ("step_steer", "sine_sweep", "slow_ramp")

# Keys of sensors.noise_std in the yaml, in the yaml units.
NOISE_KEYS: tuple[str, ...] = ("yaw_rate_degs", "ay", "ax", "speed_kmh", "swa_deg", "torque_Nm")


@dataclass
class ScenarioSettings:
    """How the car is driven.

    Attributes:
        type: Scenario name, one of ``SCENARIO_TYPES``.
        radius_m: Circle radius in m. ``circle`` only.
        v_start_kmh: Speed at the start of the ramp in km/h.
        v_end_kmh: Speed at the end of the run in km/h.
        standstill_s: Seconds held at standstill before the ramp starts
            (optional, default 0), so bias removal has data to work with.
        ay_target: Steady-state lateral acceleration the steering amplitude
            is sized for, in m/s². ``step_steer`` and ``sine_sweep`` only.
        t_start: Time the step or the sweep starts in s. Straight driving
            before it. ``step_steer`` and ``sine_sweep`` only.
        rate_degs: Steering wheel rate of the ramps in deg/s. ``step_steer`` and ``slow_ramp`` only.
        hold_s: Seconds the step is held before steering back to 0. ``step_steer`` only.
        f_start_hz: Sweep start frequency in Hz. ``sine_sweep`` only.
        f_end_hz: Sweep end frequency in Hz, reached at ``duration_s``. ``sine_sweep`` only.
        amplitude_deg: Steering wheel amplitude of the triangle in deg. ``slow_ramp`` only.
    """

    type: str
    radius_m: float
    v_start_kmh: float
    v_end_kmh: float
    standstill_s: float = 0.0
    ay_target: float = 0.0
    t_start: float = 0.0
    rate_degs: float = 0.0
    hold_s: float = 0.0
    f_start_hz: float = 0.0
    f_end_hz: float = 0.0
    amplitude_deg: float = 0.0


@dataclass
class SensorSettings:
    """Sensor noise. Biases live in the disturbance file, not here.

    Attributes:
        noise_std: Noise standard deviation per signal, in the yaml units
            (keys ``yaw_rate_degs``, ``ay``, ``ax``, ``speed_kmh``, ``swa_deg``, ``torque_Nm``).
        road_slope_error_pct: Noise std of the ECU road slope estimate in %.
    """

    noise_std: dict[str, float]
    road_slope_error_pct: float


@dataclass
class OutputSettings:
    """Optional output columns (FR-S7).

    Attributes:
        camera_c0c1: Write camera ``c0``/``c1`` columns when True.
        T_req: Write the ``T_req`` column when True.
    """

    camera_c0c1: bool = False
    T_req: bool = False


@dataclass
class SimConfig:
    """Everything read from ``<scenario>.yaml``.

    Attributes:
        name: Scenario file name without extension, e.g. ``"circle"``.
        seed: Random seed; same seed gives identical files (FR-S5).
        dt: Simulation step in s.
        duration_s: Run length in s.
        scenario: Driving input settings.
        sensors: Sensor noise settings.
        outputs: Optional output switches.
    """

    name: str
    seed: int
    dt: float
    duration_s: float
    scenario: ScenarioSettings
    sensors: SensorSettings
    outputs: OutputSettings


@dataclass
class Vehicle:
    """The full true vehicle from ``vehicle-true.csv``, in SI units.

    The Pacejka stiffness factor ``B`` is not a parameter: it is set per axle
    so that the curve's slope at zero slip equals ``Cf`` / ``Cr`` exactly
    (see ``tyre.lateral_force``). ``Cf`` and ``Cr`` are therefore the true
    values that tab (a) is scored against.

    Attributes:
        m: Mass in kg.
        Iz: Yaw inertia in kg·m².
        lf: CoG to front axle in m.
        lr: CoG to rear axle in m.
        steering_ratio: Steering wheel angle / road wheel angle.
        Cf: Front axle cornering stiffness in N/rad.
        Cr: Rear axle cornering stiffness in N/rad.
        pacejka_C: Pacejka shape factor.
        pacejka_D: Pacejka peak factor (friction coefficient).
        pacejka_E: Pacejka curvature factor.
        roll_stiffness: Total roll stiffness in N·m/rad.
        h_cg: CoG height in m.
        track: Track width in m.
        wheel_radius: Wheel radius in m.
        gear_ratio: Front motor to wheel gear ratio.
        J_c: Steering column inertia in kg·m².
        B_c: Steering column damping in Nm·s/rad.
        k_tb: Steering column stiffness (torsion bar stand-in) in Nm/rad.
        T_fric: Steering column Coulomb friction in Nm.
        tau_d: EPS motor torque delay in s.
    """

    m: float
    Iz: float
    lf: float
    lr: float
    steering_ratio: float
    Cf: float
    Cr: float
    pacejka_C: float
    pacejka_D: float
    pacejka_E: float
    roll_stiffness: float
    h_cg: float
    track: float
    wheel_radius: float
    gear_ratio: float
    J_c: float
    B_c: float
    k_tb: float
    T_fric: float
    tau_d: float


@dataclass
class ChangePoint:
    """One row of ``<scenario>-disturbance.csv``, in the file's units.

    Attributes:
        t: Time the change starts in s.
        bank_deg: Road bank in deg.
        grade_pct: Road grade in %.
        b_r_degs: Yaw-rate sensor bias in deg/s.
        b_ax: ``a_x`` sensor bias in m/s².
        b_ay: ``a_y`` sensor bias in m/s².
        Cf_scale: Multiplier on ``Cf``.
        Cr_scale: Multiplier on ``Cr``.
        m_add_kg: Added load in kg.
        T_hands_Nm: Driver hand torque on the column in Nm.
    """

    t: float
    bank_deg: float
    grade_pct: float
    b_r_degs: float
    b_ax: float
    b_ay: float
    Cf_scale: float
    Cr_scale: float
    m_add_kg: float
    T_hands_Nm: float


def load_inputs(config_path: Path) -> tuple[SimConfig, Vehicle, list[ChangePoint]]:
    """Reads the three input files of one scenario.

    ``vehicle-true.csv`` and ``<name>-disturbance.csv`` are looked up in the
    same folder as the yaml file.

    Args:
        config_path: Path to ``<scenario>.yaml``.

    Returns:
        The scenario config, the true vehicle and the change points.
    """
    config_path = Path(config_path)
    config = load_config(config_path)
    vehicle = load_vehicle(config_path.parent / "vehicle-true.csv")
    change_points = load_disturbance(config_path.parent / f"{config.name}-disturbance.csv")
    return config, vehicle, change_points


def load_config(path: Path) -> SimConfig:
    """Reads ``<scenario>.yaml``.

    Args:
        path: Path to the yaml file.

    Returns:
        The scenario config.

    Raises:
        ValueError: If a required field is missing, the scenario type is
            unknown, an open-loop scenario has zero speed or starts after the
            end of the run, or an optional output not modelled yet is switched on.
    """
    path = Path(path)
    with path.open() as f:
        data = yaml.safe_load(f) or {}
    if not isinstance(data, dict):
        raise ValueError(f"{path}: expected a yaml mapping")
    _require(data, ["seed", "dt", "duration_s", "scenario", "sensors"], str(path))

    scenario = data["scenario"] or {}
    _require(scenario, ["type", "v_start_kmh", "v_end_kmh"], f"{path} (scenario)")
    if scenario["type"] not in SCENARIO_TYPES:
        raise ValueError(f"{path}: unknown scenario type {scenario['type']!r}, expected one of {SCENARIO_TYPES}")
    _require(scenario, list(SCENARIO_KEYS[scenario["type"]]), f"{path} (scenario)")

    sensors = data["sensors"] or {}
    _require(sensors, ["noise_std", "road_slope_error_pct"], f"{path} (sensors)")
    _require(sensors["noise_std"] or {}, list(NOISE_KEYS), f"{path} (sensors.noise_std)")

    outputs = OutputSettings(**{k: bool(v) for k, v in (data.get("outputs") or {}).items()})
    requested = [name for name, on in vars(outputs).items() if on]
    if requested:
        raise ValueError(f"{path}: outputs {', '.join(requested)} are not modelled yet; set them to false")

    settings = ScenarioSettings(
        type=scenario["type"],
        v_start_kmh=float(scenario["v_start_kmh"]),
        v_end_kmh=float(scenario["v_end_kmh"]),
        **{k: float(scenario.get(k, 0.0)) for k in _OPTIONAL_SCENARIO_KEYS},
    )
    if settings.type in OPEN_LOOP_TYPES:
        _check_open_loop(settings, float(data["duration_s"]), str(path))

    return SimConfig(
        name=path.stem,
        seed=int(data["seed"]),
        dt=float(data["dt"]),
        duration_s=float(data["duration_s"]),
        scenario=settings,
        sensors=SensorSettings(
            noise_std={k: float(sensors["noise_std"][k]) for k in NOISE_KEYS},
            road_slope_error_pct=float(sensors["road_slope_error_pct"]),
        ),
        outputs=outputs,
    )


# ScenarioSettings fields read with a default of 0 when absent from the yaml.
_OPTIONAL_SCENARIO_KEYS: tuple[str, ...] = (
    "radius_m",
    "standstill_s",
    "ay_target",
    "t_start",
    "rate_degs",
    "hold_s",
    "f_start_hz",
    "f_end_hz",
    "amplitude_deg",
)


def _check_open_loop(sc: ScenarioSettings, duration_s: float, source: str) -> None:
    """Checks the settings of a step-steer, sine-sweep or slow-ramp scenario.

    The car must be moving from ``t_start`` on (the ISO 7401 amplitude is
    sized from the speed), and the manoeuvre must start before the run ends.

    Args:
        sc: Scenario settings.
        duration_s: Run length in s.
        source: File name, used in the error message.

    Raises:
        ValueError: On a zero speed, a ``t_start`` outside the run, a
            non-positive rate, amplitude or frequency, or an ``f_end_hz`` below ``f_start_hz``.
    """
    if sc.v_start_kmh <= 0 or sc.v_end_kmh <= 0:
        raise ValueError(f"{source}: {sc.type} needs v_start_kmh and v_end_kmh > 0")
    if not sc.standstill_s <= sc.t_start < duration_s:
        raise ValueError(f"{source}: {sc.type} needs standstill_s <= t_start < duration_s")
    if sc.type in ("step_steer", "slow_ramp") and sc.rate_degs <= 0:
        raise ValueError(f"{source}: {sc.type} needs rate_degs > 0")
    if sc.type == "slow_ramp" and sc.amplitude_deg <= 0:
        raise ValueError(f"{source}: slow_ramp needs amplitude_deg > 0")
    if sc.type == "sine_sweep" and not 0 < sc.f_start_hz <= sc.f_end_hz:
        raise ValueError(f"{source}: sine_sweep needs 0 < f_start_hz <= f_end_hz")


def load_vehicle(path: Path) -> Vehicle:
    """Reads ``vehicle-true.csv`` (columns ``parameter``, ``value``, ``unit``).

    Args:
        path: Path to the csv file.

    Returns:
        The true vehicle.

    Raises:
        ValueError: If a required parameter is missing.
    """
    path = Path(path)
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        _require(dict.fromkeys(reader.fieldnames or []), ["parameter", "value"], str(path))
        params = {row["parameter"].strip(): float(row["value"]) for row in reader if row["parameter"]}
    names = [f.name for f in fields(Vehicle)]
    _require(params, names, str(path))
    return Vehicle(**{name: params[name] for name in names})


def load_disturbance(path: Path) -> list[ChangePoint]:
    """Reads ``<scenario>-disturbance.csv``.

    Args:
        path: Path to the csv file.

    Returns:
        Change points sorted by ``t``. The first one starts at t = 0.

    Raises:
        ValueError: If a column is missing, or there is no row at t = 0.
    """
    path = Path(path)
    names = [f.name for f in fields(ChangePoint)]
    with path.open(newline="") as f:
        reader = csv.DictReader(f)
        _require(dict.fromkeys(reader.fieldnames or []), names, str(path))
        change_points = [ChangePoint(**{n: float(row[n]) for n in names}) for row in reader]
    change_points.sort(key=lambda p: p.t)
    if not change_points or change_points[0].t != 0.0:
        raise ValueError(f"{path}: needs a change point at t = 0")
    return change_points


def _require(data: dict, keys: list[str], source: str) -> None:
    """Fails if any of ``keys`` is missing from ``data``.

    Args:
        data: Parsed file content.
        keys: Required key names.
        source: File name, used in the error message.

    Raises:
        ValueError: Listing every missing key and the file it is missing from.
    """
    missing = [k for k in keys if k not in data]
    if missing:
        raise ValueError(f"{source}: missing required {', '.join(missing)}")
