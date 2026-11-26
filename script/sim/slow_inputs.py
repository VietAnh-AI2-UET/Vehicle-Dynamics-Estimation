"""Export independent simulated road-tilt observations for the slow estimator."""

import csv
from hashlib import sha256
from math import radians

import numpy as np


TILT = dict(period_s=.02, delay_s=.03, max_age_s=.06, angle_sigma_deg=.1,
            camera_clock="synthetic-road-normal-clock", capture_clock="research-bank-clock")


def write_companions(ego_path, config, vehicle, states, conditions):
    folder = ego_path.parent
    tilt = folder / "road-tilt-observations.csv"
    nominal = folder / "vehicle-nominal.csv"
    rng = np.random.default_rng(np.random.SeedSequence([config.seed, 83741]))
    ego_hash = sha256(ego_path.read_bytes()).hexdigest()
    sigma = radians(TILT["angle_sigma_deg"])
    with tilt.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("sensor_clock", "capture_clock", "epoch", "source_t", "arrive_t", "valid_until_t",
                         "angle_rad", "sigma_rad", "ego_sha256"))
        for state, condition in zip(states[::2], conditions[::2], strict=True):
            time = round(state.t, 2)
            writer.writerow((TILT["camera_clock"], TILT["capture_clock"], 0, time,
                             round(time + TILT["delay_s"], 2), round(time + TILT["max_age_s"], 2),
                             condition.bank + rng.normal(0., sigma), sigma, ego_hash))
    with nominal.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(("parameter", "value"))
        writer.writerows((("Cf0", vehicle.Cf), ("Cr0", vehicle.Cr), ("Iz", vehicle.Iz)))
    return [tilt, nominal]
