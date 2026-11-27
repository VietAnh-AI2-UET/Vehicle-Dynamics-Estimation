"""Prepare the native CSV inputs for each tab of the packaged Member B demo."""
import argparse
from pathlib import Path
from shutil import copyfile

from benchmarks.member_b_bank_dropout import CONFIGS, export
from script.sim.run import run


def prepare(out: Path):
    bank = out / "step_steer"
    export(bank, bank=True)
    slow = "cf-drop-1676106"
    run(CONFIGS / "online-demo" / slow / f"{slow}.yaml", out, slow_inputs=True)
    run(CONFIGS / "lane_keep.yaml", out)
    for folder in (bank, out / "lane_keep"):
        copyfile(CONFIGS / "lane_keep-nominal.csv", folder / "vehicle-nominal.csv")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("data/member-b-tab-demos"))
    args = parser.parse_args()
    prepare(args.out)
    print(f"Prepared Member B demo inputs in {args.out.resolve()}")
