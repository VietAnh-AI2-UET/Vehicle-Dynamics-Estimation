"""Causal M9 research replay. Run from repo root with the project Python."""
from pathlib import Path
from dataclasses import replace
import argparse
import csv
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from benchmarks.member_a_adapter import handwheel_frame
from script.sim.config import load_inputs
from script.sim.run import simulate
from script.sim.sensors import make_ego
from vde.driver_torque import HandwheelCalibration, HandwheelTorqueEstimator


def make_case(group, index, *, seed_offset=None, variable_schedule=False, speed_noise=None, speed_noise_seed=None):
    cfg, vehicle, points = load_inputs(ROOT / "script/sim/configs/lane_keep.yaml")
    noise_speed = 0.0
    if group != "standard":
        offset = seed_offset if seed_offset is not None else {"development": 400, "holdout": 800, "speed_noise": 800}[group]
        rng = np.random.default_rng(offset + index)
        speed = rng.uniform(60, 90)
        sc = replace(cfg.scenario, v_start_kmh=speed, v_end_kmh=speed,
                     lane_offset_m=rng.uniform(-.7, .7), radius_m=rng.uniform(230, 600),
                     curve_start_m=rng.uniform(130, 350))
        driver = replace(cfg.driver, k_arm=rng.uniform(23, 38), B_arm=rng.uniform(.7, 1.3),
                         tau_hands=rng.uniform(.055, .16), tau_arm=rng.uniform(.11, .19))
        sensors = replace(cfg.sensors, noise_std=dict(cfg.sensors.noise_std, torque_Nm=rng.uniform(.012, .05)))
        cfg = replace(cfg, seed=offset+index, scenario=sc, driver=driver, sensors=sensors,
                      eps=replace(cfg.eps, assist_gain=rng.uniform(.25, .62)))
        schedule = [(0, 0), (round(rng.uniform(1, 4), 2), 1), (round(rng.uniform(8, 14), 2), 0),
                    (round(rng.uniform(16, 21), 2), 1), (round(rng.uniform(24, 32), 2), 0),
                    (round(rng.uniform(34, 37), 2), 1)]
        if index % 8 == 6:
            schedule = [(0, 0), (2, 1)]
        if index % 8 == 7:
            schedule = [(0, 0)]
        if variable_schedule and index % 8 < 6:
            on = int(rng.integers(2))
            schedule = [(0, on)]
            while True:
                next_t = round(schedule[-1][0] + rng.uniform(2.5, 9.0), 2)
                if next_t >= cfg.duration_s - 1:
                    break
                on = 1 - on
                schedule.append((next_t, on))
        points = [replace(points[0], t=t, hands_on=on) for t, on in schedule]
        if group == "speed_noise":
            noise_speed = .25  # deg/s RMS added to otherwise noiseless M10 speed
        if speed_noise is not None:
            noise_speed = speed_noise
    states, conditions = simulate(cfg, vehicle, points)
    ego = make_ego(states, conditions, cfg, vehicle)
    wheel_deg = np.degrees(ego["swa_speed"])
    if noise_speed:
        wheel_deg += np.random.default_rng(3700+index if speed_noise_seed is None else speed_noise_seed).normal(
            0, noise_speed, len(states))
    estimator = HandwheelTorqueEstimator(HandwheelCalibration(vehicle.J_sw, vehicle.B_sw, vehicle.T_fric_sw,
                                                               "M10 calibration"), driver_actor="simulated_driver")
    torques, flags = [], []
    for i, (angle, speed, sensor) in enumerate(zip(np.degrees(ego["swa"]), wheel_deg, ego["steer_torque"])):
        frame = handwheel_frame({"Steering wheel angle": str(angle), "Steering wheel speed": str(speed),
                                 "Steering torque": str(sensor)}, i / 100, "research")
        result = estimator.step(frame)
        flags.append(-1 if result.hands_on is None else int(result.hands_on))
        torques.append(np.nan if result.driver_torque_nm is None else result.driver_torque_nm)
    return (np.array(torques), np.radians(wheel_deg), np.array(flags),
            np.array([s.hands_on for s in states], dtype=int))


def lag(x, n):
    return np.r_[np.full(n, np.nan), x[:-n]]


def features(torque, omega):
    # Integral of measured speed avoids differentiating noisy measured angles.
    theta = np.cumsum(omega * .01)
    def trailing(x):
        return (x + lag(x, 1) + lag(x, 2)) / 3
    t = trailing(torque)
    target = trailing(torque + 30 * theta + omega)
    # Predict today's arm target from two prior disjoint windows under continued grip.
    def innovation(x):
        return x - 2 * lag(x, 6) + lag(x, 12)
    sign = np.sign(lag(t, 6))
    return (abs(lag(t, 6)), -sign * innovation(target), -sign * innovation(t),
            sign * (lag(t, 6) - t), sign * (omega - lag(omega, 6)))


def prototype(torque, base, feat, sensitivity, use_wheel, guarded=False):
    level, arm_change, torque_change, drop, motion = feat
    if use_wheel:
        change = (arm_change > np.maximum(sensitivity, .18 * level)) & (motion < -.045)
    else:
        change = torque_change > np.maximum(sensitivity, .18 * level)
    trigger = (level > .55) & (drop > .085 * level) & change
    if guarded:
        # Require a stable, already-confirmed effort before interpreting its sudden loss.
        earlier = np.array([lag(torque, j) for j in range(7, 27)])
        spread = earlier.max(axis=0) - earlier.min(axis=0)
        trigger &= (spread < .20 * level) & (level > .8)
        trigger &= np.logical_and.reduce([lag(base, j) == 1 for j in range(1, 28)])
    prediction = base.copy()
    release_level = None
    for i, on in enumerate(base):
        if on != 1:
            release_level = None
            continue
        if release_level is not None and (i - start >= 75 or direction * torque[i] > 1.12 * release_level
                                          or direction * torque[i] < -.5):
            release_level = None
        if release_level is None and trigger[i]:
            start, direction, release_level = i, np.sign(torque[i-6]), level[i]
        if release_level is not None:
            prediction[i] = 0
    return prediction


def score(flags, truth):
    release = np.flatnonzero(np.diff(truth) == -1) + 1
    delays = []
    for start in release:
        end = next((i for i in range(start + 1, len(truth)) if truth[i]), len(truth))
        matches = np.flatnonzero(flags[start:end] == 0)
        delays.append(int(matches[0])*10 if len(matches) else -1)
    return dict(fp=int(((flags == 1) & (truth == 0)).sum()), off=int((truth == 0).sum()),
                fn=int(((flags == 0) & (truth == 1)).sum()), on=int((truth == 1).sum()),
                valid=int((flags >= 0).sum()), frames=len(flags), delays_ms=" ".join(map(str, delays)))


def straight_control():
    """Two identical sensor histories with different scheduled contact."""
    cfg, vehicle, points = load_inputs(ROOT / "script/sim/configs/lane_keep.yaml")
    cfg = replace(cfg, scenario=replace(cfg.scenario, lane_offset_m=0., curve_start_m=5000.))
    histories = []
    labels = []
    for schedule in ([points[0]], points):
        states, conditions = simulate(cfg, vehicle, schedule)
        histories.append(make_ego(states, conditions, cfg, vehicle))
        labels.append(np.array([s.hands_on for s in states]))
    keys = ("swa", "swa_speed", "steer_torque", "steer_motor_torque")
    differences = {k: float(np.max(np.abs(histories[0][k] - histories[1][k]))) for k in keys}
    print("Straight, zero steering demand:", differences, "opposite labels:", sum(labels[0] != labels[1]))
    assert max(differences.values()) == 0.0 and np.any(labels[0] != labels[1])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("group", choices=["standard", "development", "holdout", "speed_noise"])
    parser.add_argument("--cases", type=int, default=16)
    args = parser.parse_args()
    if args.group == "standard":
        straight_control()
    rows = []
    for i in range(1 if args.group == "standard" else args.cases):
        torque, omega, baseline, truth = make_case(args.group, i)
        feat = features(torque, omega)
        options = [("baseline", baseline)]
        for wheel, guarded in [(False, False), (True, False), (True, True)]:
            for cutoff in [.2, .32, .48, .65]:
                if args.group in {"holdout", "speed_noise"} and (not guarded or cutoff != SELECTED):
                    continue
                name = f"{'guarded' if guarded else 'wheel' if wheel else 'torque'}-{cutoff}"
                options.append((name, prototype(torque, baseline, feat, cutoff, wheel, guarded)))
        for name, pred in options:
            rows.append(dict(case=i, method=name, **score(pred, truth)))
    path = Path(__file__).with_name(args.group + ".csv")
    with path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    for name in dict.fromkeys(row["method"] for row in rows):
        part = [r for r in rows if r["method"] == name]
        print(name, {key: sum(r[key] for r in part) for key in ["fp", "off", "fn", "on", "valid", "frames"]})


# Highest development sensitivity cutoff with no additional missed hands-on samples.
SELECTED = .65
if __name__ == "__main__":
    main()
