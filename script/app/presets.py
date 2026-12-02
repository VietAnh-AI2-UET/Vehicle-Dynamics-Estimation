"""Fixed test files for tabs (a) and (d). One button fills every upload box of the tab.

The files come from ``data/sim``, written by "Run simulator". Both tabs get the same
"normal drive" (straight first, for the standstill gyro offset), as in the online evaluation.
"""

import base64
from pathlib import Path

from script.estimators.online.evaluate.experiments import DRIVE

SIM_ROOT = Path(__file__).resolve().parents[2] / "data" / "sim"

# ISO key in sidebar D → simulator scenario folder (batch prior K_lat0, u_fr0).
D_ISO_SCENARIOS = {"step": "step_steer", "sweep": "sine_sweep", "ramp": "slow_ramp"}


def files(tab: str, root: Path = SIM_ROOT) -> dict[str, Path]:
    """Upload box id → file to load into it.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.

    Returns:
        One entry per upload box filled, in sidebar order.
    """
    out = {f"{tab}-seg{i}-ego": root / name / f"{name}-ego.csv" for i, name in enumerate(DRIVE, 1)}
    if tab == "a":
        out["a-measured-file"] = root / "circle" / "vehicle-measured.csv"
        out["a-nominal-file"] = root / "circle" / "vehicle-nominal.csv"
        out["a-reference-file"] = root / "circle" / "vehicle-reference.csv"
    else:
        out |= {f"d-{key}-ego": root / name / f"{name}-ego.csv" for key, name in D_ISO_SCENARIOS.items()}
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
