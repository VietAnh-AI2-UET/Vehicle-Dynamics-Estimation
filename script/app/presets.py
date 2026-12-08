"""Fixed test files for tabs (a), (d) and Sidebar O ((b), (c), (e)). One button fills every upload box.

The files come from ``data/sim``, written by "Run simulator". Tab (a) loads the 6-segment
"normal drive" (straight first, for the standstill gyro offset) or a long drive. Tab (d)
loads only a long drive. Sidebar O loads ``driver_override``. A long drive is the 1200 s
chain in ``script/sim/configs/long_drive``, joined into one log (``<drive>/<drive>-ego.csv``)
by "Run simulator".
"""

import base64
from pathlib import Path

from script.estimators.online.evaluate.experiments import DRIVE

SIM_ROOT = Path(__file__).resolve().parents[2] / "data" / "sim"
CONFIGS = Path(__file__).resolve().parents[2] / "script" / "sim" / "configs"

# Test drives tab (a) can load: key → label. "normal" fills the six slots, the others the long-drive box.
A_DRIVES: dict[str, str] = {
    "normal": "Normal drive (6 segments, ~290 s)",
    "long": "Long drive (35 segments, 1200 s)",
    "long_kstep": "Long drive, grip ×0.85 from 800 s",
}

# Test drives tab (d) can load: only the long drives.
D_DRIVES: dict[str, str] = {k: v for k, v in A_DRIVES.items() if k != "normal"}

# Long-drive key → folder in data/sim that holds its joined log ``<folder>-ego.csv``.
LONG_DRIVE_FOLDERS = {"long": "long_drive", "long_kstep": "long_drive_kstep"}

# ISO key in sidebar D → simulator scenario folder (batch prior K_lat0, u_fr0).
D_ISO_SCENARIOS = {"step": "step_steer", "sweep": "sine_sweep", "ramp": "slow_ramp"}
# Fixed simulator scenario loaded by Sidebar O ((b), (c), (e)).
O_SCENARIO = "driver_override"


def long_drive(kstep: bool, configs: Path = CONFIGS) -> list[str]:
    """Segment names of the long drive, in drive order.

    Args:
        kstep: True: segments 1–24 from ``long_drive``, then the grip ×0.85 ones from ``long_drive_kstep``.
        configs: The simulator config folder.

    Returns:
        e.g. ``["ld01_straight_60", …, "ld35_lane_keep_60"]``.
    """
    names = sorted(p.stem for p in (configs / "long_drive").glob("ld*.yaml"))
    if not kstep:
        return names
    after = sorted(p.stem for p in (configs / "long_drive_kstep").glob("ldk*.yaml"))
    first = int(after[0][3:5]) if after else len(names) + 1
    return [n for n in names if int(n[2:4]) < first] + after


def files(tab: str, root: Path = SIM_ROOT, drive: str | None = None) -> dict[str, Path | list[Path]]:
    """Upload box id → file to load into it.

    Args:
        tab: ``"a"``, ``"d"`` or ``"o"`` (Sidebar O).
        root: Simulator output folder.
        drive: An ``A_DRIVES`` key (tab a, default "normal") or ``D_DRIVES`` key (tab d, default "long").
            Unused for ``"o"``. A long drive fills the box ``<tab>-long-file`` with its joined log.

    Returns:
        One entry per upload box filled, in sidebar order. The (d) references box takes a list.
    """
    if tab == "o":
        src = root / O_SCENARIO
        return {
            "o-ego-file": src / f"{O_SCENARIO}-ego.csv",
            "o-gt-file": src / f"{O_SCENARIO}-gt.csv",
            "o-truth-file": src / f"{O_SCENARIO}-sim-truth.csv",
            "o-reference-file": src / "vehicle-reference.csv",
            "o-measured-file": src / "vehicle-measured.csv",
            "o-handwheel-file": src / "vehicle-handwheel.csv",
            "o-tilt-file": src / "road-tilt-observations.csv",
            "o-nominal-file": src / "vehicle-nominal.csv",
        }
    drive = drive or ("normal" if tab == "a" else "long")
    folder = LONG_DRIVE_FOLDERS.get(drive, "")
    if drive == "normal":
        out = {f"{tab}-seg{i}-ego": root / name / f"{name}-ego.csv" for i, name in enumerate(DRIVE, 1)}
    else:
        out = {f"{tab}-long-file": root / folder / f"{folder}-ego.csv"}
    if tab == "a":
        out["a-measured-file"] = root / "circle" / "vehicle-measured.csv"
        out["a-nominal-file"] = root / "circle" / "vehicle-nominal.csv"
        out["a-reference-file"] = root / "circle" / "vehicle-reference.csv"
    else:
        out |= {f"d-{key}-ego": root / name / f"{name}-ego.csv" for key, name in D_ISO_SCENARIOS.items()}
        out["d-refs-file"] = [root / folder / f"{folder}-{kind}.csv" for kind in ("gt", "sim-truth")]
    return out


def load(tab: str, root: Path = SIM_ROOT, drive: str | None = None) -> tuple[dict[str, tuple[str, str]], list[Path]]:
    """Reads the tab's fixed files as ``dcc.Upload`` values.

    Args:
        tab: ``"a"`` or ``"d"``.
        root: Simulator output folder.
        drive: A test-drive key, as in ``files``.

    Returns:
        ``(uploads, missing)``: box id → ``(data URL, file name)`` for every file found
        (lists of both for a multi-file box), and the files that do not exist.
    """
    uploads, missing = {}, []
    for box, entry in files(tab, root, drive).items():
        paths = entry if isinstance(entry, list) else [entry]
        found = [p for p in paths if p.is_file()]
        missing += [p for p in paths if not p.is_file()]
        if not found:
            continue
        values = [(f"data:text/csv;base64,{base64.b64encode(p.read_bytes()).decode()}", p.name) for p in found]
        uploads[box] = ([c for c, _ in values], [n for _, n in values]) if isinstance(entry, list) else values[0]
    return uploads, missing
