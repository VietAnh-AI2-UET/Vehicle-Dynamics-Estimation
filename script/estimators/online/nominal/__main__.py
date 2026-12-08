"""Entry point: ``python -m script.estimators.online.nominal --measured <csv> --drive <csv> [<csv> ...]``."""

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
        prog="python -m script.estimators.online.nominal",
        description="Online (a): learn k, i_s, delta_off from a normal drive (cleaned ego logs).",
    )
    parser.add_argument("--measured", type=Path, required=True, help="measured parameters csv")
    parser.add_argument("--drive", type=Path, nargs="+", required=True, help="cleaned ego csv per segment, in order")
    parser.add_argument("--nominal-set", type=Path, help="offline (a) nominal-set.csv (Cf0, Cr0, Iz)")
    parser.add_argument("--Cf0", type=float, help="front stiffness prior by hand, N/rad")
    parser.add_argument("--Cr0", type=float, help="rear stiffness prior by hand, N/rad")
    parser.add_argument("--yaw-bias", type=float, help="known yaw-rate sensor offset, rad/s (e.g. from M2)")
    parser.add_argument("--config", type=Path, help="JSON tuning overrides")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_DIR, help="output folder")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Runs online (a) from the command line.

    Args:
        argv: Arguments without the program name.

    Returns:
        Exit code, 0 on success.
    """
    args = parse_args(argv)
    try:
        written = run.run(args.measured, args.drive, args.nominal_set, args.Cf0, args.Cr0, args.config, args.out, args.yaw_bias)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
