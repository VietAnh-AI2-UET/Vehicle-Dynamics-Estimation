"""Entry point: ``python -m script.app [--port 8050]``, then open http://localhost:8050."""

import argparse
from pathlib import Path

from dash import Dash
from flask import send_file

from . import callbacks, layout

ASSETS = Path(__file__).parent / "assets"


def create_app(state_replay: Path | None = None) -> Dash:
    """Builds the Dash app: layout plus callbacks.

    Returns:
        The app, ready to run.
    """
    app = Dash(__name__, assets_folder=str(ASSETS), title="Vehicle Dynamics Estimation")
    replay_url = None
    if state_replay is not None:
        replay_file = state_replay.resolve(strict=True)
        if not replay_file.is_file() or replay_file.suffix.lower() != ".html":
            raise ValueError("state replay must be a local HTML file")

        @app.server.get("/state-replay")
        def serve_state_replay():
            return send_file(replay_file, mimetype="text/html")

        replay_url = app.get_relative_path("/state-replay")
    app.layout = layout.build_layout(replay_url)
    callbacks.register(app, state_replay_url=replay_url)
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
    parser.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to reach the UI from outside a container")
    parser.add_argument("--debug", action="store_true", help="auto-reload on code change")
    parser.add_argument("--state-replay", type=Path, help="verified local HTML replay for tab (b)")
    args = parser.parse_args(argv)
    create_app(args.state_replay).run(host=args.host, port=args.port, debug=args.debug)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
