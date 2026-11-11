"""Entry point: ``python -m script.estimators.nominal --measured <csv> [--circle <csv>] [--step <csv>] [--sweep <csv>]``."""

import argparse
from pathlib import Path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments: ``measured`` (required), ``circle``, ``step``,
        ``sweep`` (each a path or None) and ``out`` (output folder).
    """
    # TODO: --measured required; --circle, --step, --sweep optional; --out default data/nominal
    args = argparse.Namespace(measured=Path(), circle=None, step=None, sweep=None, out=Path("data/nominal"))
    return args


def main(argv: list[str] | None = None) -> int:
    """Runs nominal identification from the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    # TODO: args = parse_args(argv); run.run(...); print written files
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
