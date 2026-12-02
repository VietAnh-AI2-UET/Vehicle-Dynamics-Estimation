"""Entry point: ``python -m script.estimators.online.EPS [--step/--sweep/--ramp <csv>] [--drive <csv> ...]``."""

import argparse
import sys
from pathlib import Path

from . import run


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments.
    """
    parser = argparse.ArgumentParser(
        prog="python -m script.estimators.online.EPS",
        description="Online (d): K_lat, u_fr from a normal drive; batch K_lat0, u_fr0 from ISO logs.",
    )
    parser.add_argument("--drive", type=Path, nargs="+", help="cleaned ego csv per drive segment, in order")
    parser.add_argument("--step", type=Path, help="cleaned step ego csv (batch prior)")
    parser.add_argument("--sweep", type=Path, help="cleaned sine-sweep ego csv (batch prior)")
    parser.add_argument("--ramp", type=Path, help="cleaned slow-ramp ego csv (batch prior)")
    parser.add_argument("--prior", type=Path, help="earlier online-eps-prior.csv, used without ISO logs")
    parser.add_argument("--config", type=Path, help="JSON tuning overrides (t_max lives here)")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_DIR, help="output folder")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Runs online (d) from the command line.

    Args:
        argv: Arguments without the program name.

    Returns:
        Exit code, 0 on success.
    """
    args = parse_args(argv)
    try:
        written = run.run(args.drive, args.step, args.sweep, args.ramp, args.prior, args.config, args.out)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
