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


def files(tab: str, root: Path = SIM_ROOT) -> dict[str, Path | list[Path]]:
    """Upload box id → file to load into it.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.

    Returns:
        One entry per upload box filled, in sidebar order. The (d) references box takes a list.
    """
    out = {f"{tab}-seg{i}-ego": root / name / f"{name}-ego.csv" for i, name in enumerate(DRIVE, 1)}
    if tab == "a":
        out["a-measured-file"] = root / "circle" / "vehicle-measured.csv"
        out["a-nominal-file"] = root / "circle" / "vehicle-nominal.csv"
        out["a-reference-file"] = root / "circle" / "vehicle-reference.csv"
    else:
        out |= {f"d-{key}-ego": root / name / f"{name}-ego.csv" for key, name in D_ISO_SCENARIOS.items()}
        scenarios = list(dict.fromkeys(DRIVE))  # each drive scenario once
        out["d-refs-file"] = [root / n / f"{n}-{kind}.csv" for n in scenarios for kind in ("gt", "sim-truth")]
    return out


def load(tab: str, root: Path = SIM_ROOT) -> tuple[dict[str, tuple[str, str]], list[Path]]:
    """Reads the tab's fixed files as ``dcc.Upload`` values.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.

    Returns:
        ``(uploads, missing)``: box id → ``(data URL, file name)`` for every file found
        (lists of both for a multi-file box), and the files that do not exist.
    """
    uploads, missing = {}, []
    for box, entry in files(tab, root).items():
        paths = entry if isinstance(entry, list) else [entry]
        found = [p for p in paths if p.is_file()]
        missing += [p for p in paths if not p.is_file()]
        if not found:
            continue
        values = [(f"data:text/csv;base64,{base64.b64encode(p.read_bytes()).decode()}", p.name) for p in found]
        uploads[box] = ([c for c, _ in values], [n for _, n in values]) if isinstance(entry, list) else values[0]
    return uploads, missing
