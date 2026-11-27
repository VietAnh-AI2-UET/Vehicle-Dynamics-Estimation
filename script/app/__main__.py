"""Entry point: ``python -m script.app [--port 8050]``, then open http://localhost:8050."""

import argparse
import base64
from tempfile import TemporaryDirectory
from pathlib import Path

from dash import Dash, Input, Output, dcc
from flask import Flask, redirect, send_file
from werkzeug.middleware.dispatcher import DispatcherMiddleware

from . import callbacks, layout

ASSETS = Path(__file__).parent / "assets"


def _driver_demo_uploads(scenario="lane_keep"):
    from script.sim.run import run

    configs = Path(__file__).resolve().parents[1] / "sim" / "configs"
    with TemporaryDirectory() as tmp:
        run(configs / f"{scenario}.yaml", Path(tmp))
        folder = Path(tmp) / scenario
        paths = dict(ego=folder/f"{scenario}-ego.csv", truth=folder/f"{scenario}-sim-truth.csv",
                     measured=folder/"vehicle-measured.csv", handwheel=folder/"vehicle-handwheel.csv",
                     nominal=configs/"lane_keep-nominal.csv")
        return {key: ("data:text/csv;base64," + base64.b64encode(path.read_bytes()).decode(), path.name)
                for key, path in paths.items()}


def _case_uploads(folder: Path, tab: str):
    name = folder.name
    files = dict(ego=f"{name}-ego.csv", gt=f"{name}-gt.csv", truth=f"{name}-sim-truth.csv",
                 nominal="vehicle-nominal.csv", measured="vehicle-measured.csv",
                 reference="vehicle-reference.csv")
    if tab == "c":
        files["tilt"] = "road-tilt-observations.csv"
    if tab == "e":
        files["handwheel"] = "vehicle-handwheel.csv"
    return {key: ("data:text/csv;base64," + base64.b64encode((folder / file).read_bytes()).decode(), file)
            for key, file in files.items()}


def create_app(state_replay: Path | None = None, *, driver_demo=False, override_demo=False, slow_demo=None,
               grouped_tab=None, case_folder=None) -> Dash:
    """Builds the Dash app: layout plus callbacks.

    Returns:
        The app, ready to run.
    """
    app = Dash(__name__, assets_folder=str(ASSETS), title="Vehicle Dynamics Estimation",
               requests_pathname_prefix=f"/{grouped_tab}/" if grouped_tab else "/")
    replay_url = None
    if state_replay is not None:
        replay_file = state_replay.resolve(strict=True)
        if not replay_file.is_file() or replay_file.suffix.lower() != ".html":
            raise ValueError("state replay must be a local HTML file")

        @app.server.get("/state-replay")
        def serve_state_replay():
            return send_file(replay_file, mimetype="text/html")

        replay_url = app.get_relative_path("/state-replay")
    demo = _driver_demo_uploads("driver_override" if override_demo else "lane_keep") if driver_demo or override_demo else None
    demo_tab = grouped_tab or ("c" if slow_demo else "e")
    if case_folder or slow_demo:
        demo = _case_uploads(Path(case_folder or slow_demo).resolve(), demo_tab)
    app.layout = layout.build_layout(replay_url, driver_demo=demo, demo_tab=demo_tab)
    if grouped_tab:
        app.layout.children.append(dcc.Location(id="demo-location", refresh=True))
        app.clientside_callback(
            """function(tab) {
                const path = '/' + tab + '/';
                return ['b','c','e'].includes(tab) && window.location.pathname !== path
                    ? path : window.dash_clientside.no_update;
            }""", Output("demo-location", "href"), Input("tabs", "value"),
        )
    callbacks.register(app, state_replay_url=replay_url, run_demo=bool(demo))
    return app


def member_b_demo_server(folder):
    """Keep per-tab uploads and results isolated when navigating between packaged cases."""
    server = Flask(__name__)
    server.add_url_rule("/", "default_demo", lambda: redirect("/b/"))
    cases = {"b": "step_steer", "c": "cf-drop-1676106", "e": "lane_keep"}
    mounts = {f"/{tab}": create_app(grouped_tab=tab, case_folder=folder / name).server
              for tab, name in cases.items()}
    server.wsgi_app = DispatcherMiddleware(server.wsgi_app, mounts)
    return server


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
    demo = parser.add_mutually_exclusive_group()
    demo.add_argument("--driver-demo", action="store_true", help="open tab (e) with the M10 lane_keep simulation")
    demo.add_argument("--override-demo", action="store_true", help="open tab (e) with two scheduled driver interventions")
    demo.add_argument("--slow-demo", type=Path, help="open tab (c) with all CSVs from a generated slow case folder")
    demo.add_argument("--member-b-demo", type=Path, help="serve a separate prepared case on each of tabs b, c and e")
    parser.add_argument("--state-replay", type=Path, help="verified local HTML replay for tab (b)")
    args = parser.parse_args(argv)
    if args.member_b_demo:
        member_b_demo_server(args.member_b_demo).run(host=args.host, port=args.port, debug=args.debug)
        return 0
    create_app(args.state_replay, driver_demo=args.driver_demo, override_demo=args.override_demo,
               slow_demo=args.slow_demo).run(host=args.host, port=args.port, debug=args.debug)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
