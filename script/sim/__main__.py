"""Entry point: ``python -m script.sim <config>``."""

import argparse
from pathlib import Path


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    """Reads the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Parsed arguments: ``config`` (path to the yaml) and ``out`` (output root).
    """
    # TODO: positional config path, optional --out (default data/sim)
    args = argparse.Namespace(config=Path(), out=Path("data/sim"))
    return args


def main(argv: list[str] | None = None) -> int:
    """Runs the simulator from the command line.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    # TODO: args = parse_args(argv); run.run(args.config, args.out); print written files
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
