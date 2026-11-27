"""Score the default integrated B replay on paired bank and IMU loss experiments."""
import argparse
import csv
from dataclasses import replace
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from script.app.simulation_online import run_simulation
from script.app.simulation_scoring import exact_references
from script.sim import sensors, writers
from script.sim.config import load_inputs
from script.sim.run import simulate

CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs"
GAP = (20., 20.5)
PERIODS = {"full": (0., 32.01), "turn": (14., 26.), "pre_gap": (19., 20.),
           "gap": GAP, "post_gap": (20.5, 21.5), "steady": (16., 19.),
           "late": (28.1, 31.1)}
CHANNELS = {
    "bank": ("bank_ref", "deg"), "beta": ("beta_ref", "deg"),
    "vy": ("vy_ref", "m/s"), "r": ("r_ref", "deg/s"),
    "b_ax": ("b_ax_ref", "m/s2"), "ax_corr": ("ax_ref", "m/s2"),
    "b_ay": ("b_ay_ref", "m/s2"), "ay_corr": ("ay_ref", "m/s2"),
    "b_r": ("b_r_ref", "deg/s"), "grade": ("grade_ref", "deg"),
}


def export(folder, bank):
    config, vehicle, points = load_inputs(CONFIGS / "step_steer.yaml")
    config = replace(config, duration_s=32., scenario=replace(
        config.scenario, v_start_kmh=54., v_end_kmh=54., standstill_s=5.,
        t_start=13., ay_target=2., hold_s=14.))
    if bank:
        points.extend(replace(points[0], t=13. + step / 10, bank_deg=.3 * step)
                      for step in range(1, 11))
    states, conditions = simulate(config, vehicle, points)
    ego = sensors.make_ego(states, conditions, config, vehicle)
    return writers.write_all(folder, config, vehicle, states, conditions, ego)


def inject_gap(source):
    destination = source.with_name("imu-gap-ego.csv")
    with source.open(newline="", encoding="utf-8") as src, destination.open("w", newline="", encoding="utf-8") as dst:
        reader = csv.DictReader(src)
        writer = csv.DictWriter(dst, reader.fieldnames)
        writer.writeheader()
        for row in reader:
            if GAP[0] <= float(row["t"]) < GAP[1]:
                for column in ("Longitudinal acceleration, raw", "Lateral acceleration, raw", "Yaw rate, raw"):
                    row[column] = ""
            writer.writerow(row)
    return destination


def recovery(t, valid):
    start, end = np.searchsorted(t, GAP)
    if not valid[start - 10:start].all():
        return "unavailable_before_gap", None
    if valid[start:end].all() and valid[end:end + 10].all():
        return "continuous", None
    for i in range(end, len(t) - 9):
        if valid[i:i + 10].all():
            return "returned", round(1000 * (t[i] - t[end]))
    return "not_recovered", None


def score(case, rate, files, ego):
    run = run_simulation(ego, files[3], CONFIGS / "lane_keep-nominal.csv", "nominal",
                         integrated=True, imu_rate_hz=rate)
    assert run["m6_locked"] and run["update_count"] == 0
    t = run["t"]
    refs, _, _ = exact_references(files[1], files[2], t)
    for channel, (key, unit) in CHANNELS.items():
        est = (np.asarray([p.value for p in run["auxiliary"]["ax_corr"]], dtype=float)
               if channel == "ax_corr" else run[channel])
        quality = np.asarray([p.quality for p in run["auxiliary"]["ax_corr"]]
                             if channel == "ax_corr" else run["quality"][channel])
        ref = refs[key]
        scale = 180 / np.pi if unit.startswith("deg") else 1.
        status, delay = recovery(t, np.isfinite(est)) if case == "imu_gap" else ("", None)
        for period, (start, end) in PERIODS.items():
            window = (start <= t) & (t < end)
            paired = window & np.isfinite(ref) & np.isfinite(est)
            errors = (est[paired] - ref[paired]) * scale
            yield dict(case=case, imu_hz=rate, channel=channel, unit=unit, period=period,
                       frames=int(window.sum()), available=int(np.isfinite(est[window]).sum()),
                       degraded=int(np.count_nonzero(window & (quality == "degraded_uncertainty"))),
                       paired=int(paired.sum()), rmse=np.sqrt(np.mean(errors**2)) if errors.size else None,
                       mean_error=errors.mean() if errors.size else None,
                       recovery=status if period == "gap" else "", recovery_ms=delay if period == "gap" else None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = []
    with TemporaryDirectory() as tmp:
        flat = export(Path(tmp) / "flat", False)
        bank = export(Path(tmp) / "bank", True)
        cases = (("flat_control", flat, flat[0]), ("bank", bank, bank[0]),
                 ("imu_gap", flat, inject_gap(flat[0])))
        for case, files, ego in cases:
            for rate in (50, 100):
                rows.extend(score(case, rate, files, ego))
                print(f"{case} {rate} Hz complete", flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
