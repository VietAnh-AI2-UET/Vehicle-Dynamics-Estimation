"""Entry point: ``python -m script.app [--port 8050]``, then open http://localhost:8050."""

import argparse
from pathlib import Path

from dash import Dash

from . import callbacks, layout

ASSETS = Path(__file__).parent / "assets"


def create_app() -> Dash:
    """Builds the Dash app: layout plus callbacks.

    Returns:
        The app, ready to run.
    """
    app = Dash(__name__, assets_folder=str(ASSETS), title="Vehicle Dynamics Estimation")
    app.layout = layout.build_layout()
    callbacks.register(app)
    return app


def main(argv: list[str] | None = None) -> int:
    """Runs the UI locally.

    Args:
        argv: Arguments without the program name. ``None`` reads ``sys.argv``.

    Returns:
        Exit code, 0 on success.
    """
    parser = argparse.ArgumentParser(prog="python -m script.app", description="M11 UI (Dash, local).")
    parser.add_argument("--port", type=int, default=8050)
    parser.add_argument("--debug", action="store_true", help="auto-reload on code change")
    args = parser.parse_args(argv)
    create_app().run(port=args.port, debug=args.debug)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
