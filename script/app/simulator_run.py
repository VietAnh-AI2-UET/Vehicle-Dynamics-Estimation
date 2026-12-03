"""The "Run simulator" button: runs every scenario config and writes the logs the tabs upload.

Plain functions, so tests call them without a browser.
"""

import shutil
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

from script.app import presets
from script.sim import join as sim_join
from script.sim import run as sim_run

CONFIGS = Path(__file__).resolve().parents[1] / "sim" / "configs"


@dataclass
class SimSummary:
    """What one press of "Run simulator" did.

    Attributes:
        out_root: Folder that received one ``<scenario>/`` folder per scenario.
        done: Scenario name → number of files written.
        failed: Scenario name → error message.
    """

    out_root: Path
    done: dict[str, int] = field(default_factory=dict)
    failed: dict[str, str] = field(default_factory=dict)


def scenario_configs(configs: Path = CONFIGS) -> list[Path]:
    """Every single-scenario yaml directly in the config folder (the long-drive segment folders are not).

    Args:
        configs: The simulator config folder.

    Returns:
        Config paths, sorted.
    """
    return sorted(configs.glob("*.yaml"))


def long_drives(configs: Path = CONFIGS) -> list[str]:
    """Long drives the config folder can build: their ``data/sim`` folder names.

    Args:
        configs: The simulator config folder.

    Returns:
        e.g. ``["long_drive", "long_drive_kstep"]``. Empty when ``configs/long_drive`` is missing.
    """
    if not (configs / "long_drive").is_dir():
        return []
    return [folder for drive, folder in presets.LONG_DRIVE_FOLDERS.items()
            if drive == "long" or (configs / folder).is_dir()]


def run_all(out_root: Path = sim_run.DEFAULT_OUT_ROOT, configs: Path = CONFIGS) -> SimSummary:
    """Runs every scenario with slow inputs on, then each long drive. One failure does not stop the others.

    Args:
        out_root: Output root, default ``data/sim``.
        configs: The simulator config folder.

    Returns:
        Which scenarios ran and which failed. A long drive counts as one scenario.
    """
    summary = SimSummary(out_root=Path(out_root))
    for config in scenario_configs(configs):
        try:
            written = sim_run.run(config, out_root, slow_inputs=True)
        except (ValueError, OSError) as err:
            summary.failed[config.stem] = str(err)
            continue
        summary.done[config.stem] = len(written)
    run_long_drives(Path(out_root), configs, summary)
    return summary


# Logs of each long-drive segment that are joined into the drive's own log.
LONG_DRIVE_LOGS = ("ego", "gt", "sim-truth")


def run_long_drives(out_root: Path, configs: Path = CONFIGS, summary: SimSummary | None = None) -> list[Path]:
    """Simulates each long drive and writes it as one scenario, ``<out_root>/long_drive/``.

    The simulator runs one manoeuvre per config, so each segment is simulated on its own
    into a temporary folder. Its ``ego``, ``gt`` and ``sim-truth`` logs are then joined in
    drive order (``script.sim.join``), like one real log with a ``Segment`` column. Only
    the joined logs and the car files are kept.

    Args:
        out_root: Simulator output folder.
        configs: The simulator config folder.
        summary: Gets ``done`` / ``failed`` per drive, or None.

    Returns:
        The files written.
    """
    written: list[Path] = []
    with tempfile.TemporaryDirectory() as tmp:
        segments = Path(tmp)
        for folder in long_drives(configs):
            drive = next(k for k, v in presets.LONG_DRIVE_FOLDERS.items() if v == folder)
            names = presets.long_drive(drive == "long_kstep", configs)
            try:
                for name in names:
                    if not (segments / name).is_dir():
                        sub = "long_drive_kstep" if name.startswith("ldk") else "long_drive"
                        sim_run.run(configs / sub / f"{name}.yaml", segments)
                out = Path(out_root) / folder
                files = [sim_join.join([segments / n / f"{n}-{kind}.csv" for n in names], out / f"{folder}-{kind}.csv")
                         for kind in LONG_DRIVE_LOGS]
                for car in ("vehicle-measured.csv", "vehicle-reference.csv"):
                    shutil.copyfile(segments / names[0] / car, out / car)
                    files.append(out / car)
            except (ValueError, OSError) as err:
                if summary is not None:
                    summary.failed[folder] = str(err)
                continue
            written += files
            if summary is not None:
                summary.done[folder] = len(files)
    return written


def summary_lines(summary: SimSummary) -> list[str]:
    """The status shown under the button: one headline, then one line per failure.

    Args:
        summary: Result of ``run_all``.

    Returns:
        Lines of text.
    """
    total = len(summary.done) + len(summary.failed)
    head = f"Simulated {len(summary.done)}/{total} scenarios into {summary.out_root.as_posix()}/"
    return [head] + [f"{name}: {err}" for name, err in summary.failed.items()]
