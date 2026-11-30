"""Fixed test files for tabs (a) and (d). One button fills every upload box of the tab.

Tabs (a) and (d) always run the same simulator manoeuvres, so their inputs never change.
The files come from ``data/sim``, written by "Run simulator".
"""

import base64
from pathlib import Path

SIM_ROOT = Path(__file__).resolve().parents[2] / "data" / "sim"

# Manoeuvre key in the sidebar → simulator scenario folder.
A_SCENARIOS = {"circle": "circle", "step": "step_steer", "sweep": "sine_sweep"}
D_SCENARIOS = {"step": "step_steer", "sweep": "sine_sweep", "ramp": "slow_ramp"}


def files(tab: str, root: Path = SIM_ROOT) -> dict[str, Path]:
    """Upload box id → file to load into it.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.

    Returns:
        One entry per upload box of the tab, in sidebar order.
    """
    scenarios = A_SCENARIOS if tab == "a" else D_SCENARIOS
    out = {}
    for key, name in scenarios.items():
        out[f"{tab}-{key}-ego"] = root / name / f"{name}-ego.csv"
        out[f"{tab}-{key}-gt"] = root / name / f"{name}-gt.csv"
    if tab == "a":
        out["a-measured-file"] = root / "circle" / "vehicle-measured.csv"
    out[f"{tab}-reference-file"] = root / next(iter(scenarios.values())) / "vehicle-reference.csv"
    return out


def load(tab: str, root: Path = SIM_ROOT) -> tuple[dict[str, tuple[str, str]], list[Path]]:
    """Reads the tab's fixed files as ``dcc.Upload`` values.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.

    Returns:
        ``(uploads, missing)``: box id → ``(data URL, file name)`` for every file found,
        and the files that do not exist.
    """
    uploads, missing = {}, []
    for box, path in files(tab, root).items():
        if not path.is_file():
            missing.append(path)
            continue
        data = base64.b64encode(path.read_bytes()).decode()
        uploads[box] = (f"data:text/csv;base64,{data}", path.name)
    return uploads, missing
