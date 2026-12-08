"""Entry point: ``python -m script.estimators.online.evaluate [--sim data/sim] [--out data/online]``."""

import argparse
import sys
from pathlib import Path

from . import run


def main(argv: list[str] | None = None) -> int:
    """Runs the evaluation from the command line.

    Args:
        argv: Arguments without the program name.

    Returns:
        Exit code, 0 on success.
    """
    parser = argparse.ArgumentParser(prog="python -m script.estimators.online.evaluate",
                                     description="Score online (a) and (d) on simulator data.")
    parser.add_argument("--sim", type=Path, default=run.DEFAULT_SIM_DIR, help="simulator output folder")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_DIR, help="output folder")
    args = parser.parse_args(argv)
    try:
        written = run.run(args.sim, args.out)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
