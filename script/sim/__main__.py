"""Entry point: ``python -m script.sim <config>``."""

import argparse
import sys
from pathlib import Path

from . import run


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments: ``config`` (path to the yaml) and ``out`` (output root).
    """
    parser = argparse.ArgumentParser(prog="python -m script.sim", description="Simulator (M10).")
    parser.add_argument("config", type=Path, help="scenario yaml, e.g. script/sim/configs/circle.yaml")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_ROOT, help="output root (default data/sim)")
    parser.add_argument("--slow-inputs", action="store_true", help="also export road tilt and initial nominal values")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Runs the simulator from the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    args = parse_args(argv)
    try:
        written = run.run(args.config, args.out, slow_inputs=args.slow_inputs)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
