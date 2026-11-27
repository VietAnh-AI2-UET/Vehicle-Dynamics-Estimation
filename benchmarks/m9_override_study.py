"""Replay the provisional override policy on labelled M10 cases and matched controls."""
import argparse
import csv
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from script.app.simulation_online import run_simulation
from script.app.simulation_scoring import exact_references
from script.app.override_scoring import event_metrics
from script.sim import sensors, writers
from script.sim.config import load_inputs
from script.sim.run import simulate

CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs"


def validation_schedule(points, gradual):
    times = {10.: 8.5, 13.: 10.5, 21.: 20., 24.: 24.5}
    schedule = []
    for point in points:
        point = replace(point, t=times.get(point.t, point.t))
        if gradual and schedule and schedule[-1].driver_target_offset_m and not point.driver_target_offset_m:
            initial = schedule[-1].driver_target_offset_m
            for step in range(1, 6):
                schedule.append(replace(point, t=point.t - .6 + .1 * step,
                                        driver_target_offset_m=initial * (1 - step / 6)))
        schedule.append(point)
    return schedule


def score_case(folder, base, index, target_scale, series="original"):
    config, vehicle, points = load_inputs(CONFIGS / f"{base}.yaml")
    config.outputs.lka_overlay = True
    if index:
        config.seed = 4720 + index
        speed = (60., 75., 85.)[index - 1]
        config.scenario = replace(config.scenario, v_start_kmh=speed, v_end_kmh=speed)
        config.eps = replace(config.eps, assist_gain=(.35, .45, .60)[index - 1])
    if series != "original":
        config.seed += 1189
        if base == "driver_override":
            config.scenario = replace(config.scenario, v_start_kmh=71., v_end_kmh=71.)
            points = validation_schedule(points, gradual=series == "gradual")
    points = [replace(p, driver_target_offset_m=p.driver_target_offset_m * target_scale) for p in points]
    states, conditions = simulate(config, vehicle, points)
    ego = sensors.make_ego(states, conditions, config, vehicle)
    files = writers.write_all(folder, config, vehicle, states, conditions, ego)
    run = run_simulation(
        files[0], folder / "vehicle-measured.csv", CONFIGS / "lane_keep-nominal.csv",
        "benchmark", integrated=True, handwheel_path=folder / "vehicle-handwheel.csv",
    )
    refs, _, _ = exact_references(None, files[2], run["t"])
    label = refs["override_ref"] == 1
    active = run["override"] == 1
    events = event_metrics(run, refs["override_ref"])
    def milliseconds(field):
        return " ".join("NA" if event[field] is None else str(round(1000 * event[field])) for event in events)
    rising_edges = np.diff(np.r_[False, active].astype(int)) == 1
    return dict(
        series=series, scenario=base, seed=config.seed, speed_kmh=config.scenario.v_start_kmh,
        assist_gain=config.eps.assist_gain, target_scale=target_scale, events=len(events),
        detected=sum(event["onset"] is not None for event in events), onset_ms=milliseconds("onset"),
        opposing_torque_to_on_ms=milliseconds("since_effort"), release_tail_ms=milliseconds("tail"),
        runs_per_event=" ".join(str(event["runs"]) for event in events),
        predicted_episodes=int(np.count_nonzero(rising_edges)),
        false_on=int(np.sum(active & ~label)), negative=int(np.sum(~label)),
        missed_samples=int(np.sum((run["override"] == 0) & label)), positive=int(label.sum()),
        known=int(np.isfinite(run["override"]).sum()), total=len(label),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    cases = [("lane_keep", 0, 0.)]
    for index, amplitude in enumerate((1., -.9, 1.15, -1.1)):
        cases.extend([("driver_override", index, amplitude), ("driver_override", index, 0.)])
    rows = []
    with TemporaryDirectory() as tmp:
        for base, index, scale in cases:
            row = score_case(Path(tmp), base, index, scale)
            rows.append(row)
            print(row, flush=True)
        for base, scale, series in (("driver_override", .83, "validation"), ("driver_override", 0., "validation"),
                                   ("lane_keep", 0., "validation"), ("driver_override", .83, "gradual")):
            rows.append(score_case(Path(tmp), base, 0, scale, series))
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
