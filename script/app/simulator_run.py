"""The "Run simulator" button: runs every scenario config and writes the logs the tabs upload.

Plain functions, so tests call them without a browser.
"""

from dataclasses import dataclass, field
from pathlib import Path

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
    """Every scenario yaml: the top-level ones, then each ``online-demo/<case>/<case>.yaml``.

    Args:
        configs: The simulator config folder.

    Returns:
        Config paths, sorted.
    """
    return sorted(configs.glob("*.yaml")) + sorted(configs.glob("online-demo/*/*.yaml"))


def run_all(out_root: Path = sim_run.DEFAULT_OUT_ROOT, configs: Path = CONFIGS) -> SimSummary:
    """Runs every scenario with slow inputs on. One failing scenario does not stop the others.

    Args:
        out_root: Output root, default ``data/sim``.
        configs: The simulator config folder.

    Returns:
        Which scenarios ran and which failed.
    """
    summary = SimSummary(out_root=Path(out_root))
    for config in scenario_configs(configs):
        try:
            written = sim_run.run(config, out_root, slow_inputs=True)
        except (ValueError, OSError) as err:
            summary.failed[config.stem] = str(err)
            continue
        summary.done[config.stem] = len(written)
    return summary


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
