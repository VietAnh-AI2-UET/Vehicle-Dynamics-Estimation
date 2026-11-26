"""Entry point: ``python -m script.estimators.nominal --measured <csv> [--circle <csv>] [--step <csv>] [--sweep <csv>]``."""

import argparse
import sys
from pathlib import Path

from . import run


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments: ``measured`` (required), ``circle``, ``step``,
        ``sweep`` (each a path or None) and ``out`` (output folder).
    """
    parser = argparse.ArgumentParser(
        prog="python -m script.estimators.nominal",
        description="Nominal identification (a): Cf0, Cr0, K_us, Iz from cleaned ego logs.",
    )
    parser.add_argument("--measured", type=Path, required=True, help="measured parameters csv")
    parser.add_argument("--circle", type=Path, help="cleaned circle ego csv")
    parser.add_argument("--step", type=Path, help="cleaned step-steer ego csv")
    parser.add_argument("--sweep", type=Path, help="cleaned sine-sweep ego csv")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_DIR, help="output folder")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Runs nominal identification from the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    args = parse_args(argv)
    try:
        written = run.run(args.measured, args.circle, args.step, args.sweep, args.out)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
