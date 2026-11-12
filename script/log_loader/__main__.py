"""Entry point: ``python -m script.log_loader --ego <csv> [--gt <csv>] [--truth <csv>] [--for a b …]``."""

import argparse
import sys
from pathlib import Path

from . import run


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments: ``ego`` (required), ``gt``, ``truth``, ``features``, ``out``.
    """
    parser = argparse.ArgumentParser(
        prog="python -m script.log_loader",
        description="M12 Log Loader: raw ego/gt csv → SI, 100 Hz, code names, refs.",
    )
    parser.add_argument("--ego", type=Path, required=True, help="raw ego csv")
    parser.add_argument("--gt", type=Path, help="raw gt csv")
    parser.add_argument("--truth", type=Path, help="simulator truth csv")
    parser.add_argument("--for", dest="features", nargs="+", choices="abcde", help="check columns for these features")
    parser.add_argument("--out", type=Path, default=run.DEFAULT_OUT_DIR, help="output folder")
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    """Runs M12 from the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    args = parse_args(argv)
    try:
        written = run.run(args.ego, args.gt, args.truth, args.features, args.out)
    except (ValueError, OSError) as err:
        print(f"error: {err}", file=sys.stderr)
        return 1
    for path in written:
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
