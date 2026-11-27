"""Reproducible M9 research corpus; compatible with the previous 48-case replay."""
import argparse
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np
from research_release import make_case

HERE = Path(__file__).resolve().parent
TRACE_DIR = HERE.parents[1] / "data/m9-hands-on-local/traces"
SETS = {"standard": 1, "old": 48, "train": 128, "test": 64, "noisy": 64,
        "confirmation": 96, "confirmation_noise": 96, "ui_validation": 64, "ui_validation_noise": 64}


def generate(job):
    group, i = job
    path = TRACE_DIR / f"{group}-{i}.npz"
    if path.is_file():
        return
    if group in {"old", "standard"}:
        args = make_case("holdout" if group == "old" else group, i)
    elif group.startswith(("confirmation", "ui_validation")):
        fresh = group.startswith("ui_validation")
        args = make_case("holdout", i, seed_offset=113000 if fresh else 61000, variable_schedule=True,
                         speed_noise=.25 if group.endswith("_noise") else 0., speed_noise_seed=(173000 if fresh else 97000)+i)
    else:
        offset = 12000 if group == "train" else 31000
        # Vary both the order and duration of contact. The noisy test is a paired replay.
        sd = (.25 if i % 3 == 0 else 0.) if group == "train" else (.25 if group == "noisy" else 0.)
        args = make_case("holdout", i, seed_offset=offset, variable_schedule=True, speed_noise=sd)
    np.savez_compressed(path, torque=args[0], omega=args[1], baseline=args[2], truth=args[3])


def load_case(group, i):
    with np.load(TRACE_DIR / f"{group}-{i}.npz") as f:
        return tuple(f[key] for key in ("torque", "omega", "baseline", "truth"))


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("groups", nargs="+", choices=SETS)
    parser.add_argument("--workers", type=int, default=6)
    args = parser.parse_args()
    TRACE_DIR.mkdir(parents=True, exist_ok=True)
    if args.workers == 1:
        for group in args.groups:
            for i in range(SETS[group]):
                generate((group,i))
        raise SystemExit(0)
    with ProcessPoolExecutor(max_workers=args.workers) as pool:
        for group in args.groups:
            list(pool.map(generate, [(group, i) for i in range(SETS[group])]))
            print(group, SETS[group], flush=True)
