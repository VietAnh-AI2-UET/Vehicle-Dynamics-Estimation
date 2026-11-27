"""Paired output errors from the UI slow worker on the packaged demo cases."""
import argparse
import csv
import gzip
import json
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

from script.app.simulation_scoring import exact_references
from script.app.slow_upload import run_uploaded_slow
from script.app.tables import output_error_pct
from script.sim.run import run

CONFIGS = Path(__file__).resolve().parents[1] / "script/sim/configs/online-demo"
CASES = ("cf-drop-1676106", "straight-1676505", "cr-drop-1676107")
CHANNELS = (("r", "r_ref", "deg/s", 180 / np.pi), ("vy", "vy_ref", "m/s", 1.),
            ("ay_corr", "ay_ref", "m/s2", 1.))


def column(rows, key):
    return np.array([float(row[key]) if row[key] else np.nan for row in rows])


def score(folder):
    case = folder.name
    estimate = folder / "uploaded-slow" / "estimate"
    with gzip.open(estimate / "motion.csv.gz", "rt", newline="") as stream:
        motion = list(csv.DictReader(stream))
    with gzip.open(estimate / "parameters.csv.gz", "rt", newline="") as stream:
        parameters = list(csv.DictReader(stream))
    receipts = [json.loads(line) for line in (estimate / "receipts.jsonl").read_text().splitlines()]
    t = column(motion, "t")
    np.testing.assert_array_equal(t, column(parameters, "t"))
    gate = np.array([row["gate_open"] == "True" for row in motion])
    np.testing.assert_array_equal(gate, [row["gate_open"] == "True" for row in parameters])
    valid = np.array([row["score_valid"] == "True" for row in motion])
    versions = np.zeros(len(t), dtype=int)
    for receipt in receipts:
        i = receipt["first_applied_tick"]
        assert i == receipt["issued_tick"] + 1 and gate[i - 1]
        versions[i:] = receipt["version"]
    np.testing.assert_array_equal(versions, column(motion, "applied_version"))
    updated = versions > 0
    ratios = np.column_stack([column(parameters, k) for k in ("raw_Cf_m", "raw_Cr_m", "raw_K_us")])
    drift = np.abs(ratios - ratios[0]).max(axis=0)
    if case == "straight-1676505":
        assert not receipts and not gate.any() and np.all(drift == 0)
    # The worker has finished; only the scorer opens independent ground truth.
    refs, _, _ = exact_references(folder / f"{case}-gt.csv", None, t)
    scopes = {"open_all": gate, "open_before_update": gate & ~updated,
              "open_after_update": gate & updated, "all_after_update": updated}
    for channel, ref_key, unit, scale in CHANNELS:
        fixed = column(motion, "nominal_" + channel) * scale
        learned = column(motion, "raw_" + channel) * scale
        truth = refs[ref_key] * scale
        np.testing.assert_array_equal(fixed[~updated], learned[~updated])
        common = valid & np.isfinite(fixed) & np.isfinite(learned) & np.isfinite(truth)
        for name, mask in scopes.items():
            paired = common & mask
            y = truth[paired]
            summary = dict(case=case, updates=len(receipts), first_applied_s=t[updated][0] if updated.any() else None,
                           duration_s=t[-1] - t[0], cf_m_max_drift=drift[0], cr_m_max_drift=drift[1],
                           k_us_max_drift=drift[2], scope=name, channel=channel, unit=unit,
                           frames=int(mask.sum()), paired=int(paired.sum()), amplitude=np.ptp(y)/2 if y.size else None)
            for mode, signals in (("nominal", fixed), ("updated", learned)):
                values = signals[paired]
                summary[mode + "_rmse"] = np.sqrt(np.mean((values - y)**2)) if y.size else None
                pct = output_error_pct(values, y)
                summary[mode + "_pct"] = pct if np.isfinite(pct) else None
            yield summary


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    rows = []
    with TemporaryDirectory() as tmp:
        for case in CASES:
            files = run(CONFIGS / case / f"{case}.yaml", Path(tmp), slow_inputs=True)
            folder = Path(tmp) / case
            with files[0].open(newline="") as stream:
                t = column(list(csv.DictReader(stream)), "t")
            run_uploaded_slow(files[0], folder / "vehicle-measured.csv", folder / "vehicle-nominal.csv",
                              folder / "road-tilt-observations.csv", folder, t)
            rows.extend(score(folder))
            print(f"{case} scored", flush=True)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
