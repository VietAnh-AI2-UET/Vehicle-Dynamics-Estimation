"""Runs M12: read → rename → SI → 100 Hz → join → refs → write.

Passes data between modules and computes nothing itself.
"""

from dataclasses import dataclass, field
from pathlib import Path

from . import convert, reader, refs, resample, writers
from .reader import Table

DEFAULT_OUT_DIR = Path("data/clean")


@dataclass
class Log:
    """One cleaned log. Estimators get ``ego`` only; scoring gets the rest.

    Attributes:
        ego: Ego signals, code names, SI, 100 Hz.
        gt: Gt signals on the same grid, or None.
        refs: ``t`` + ``_ref`` columns, empty when no gt and no truth.
        tiers: Tier per ref column.
    """

    ego: Table
    gt: Table | None = None
    refs: Table = field(default_factory=dict)
    tiers: dict[str, str] = field(default_factory=dict)


def run(
    ego_path: Path,
    gt_path: Path | None = None,
    truth_path: Path | None = None,
    features: list[str] | None = None,
    out_dir: Path = DEFAULT_OUT_DIR,
) -> list[Path]:
    """Cleans one log from files and writes the result.

    Args:
        ego_path: Raw ego csv.
        gt_path: Raw gt csv, or None.
        truth_path: Simulator truth csv, or None.
        features: Features to check columns for, e.g. ``["a"]``. None skips the check.
        out_dir: Output folder.

    Returns:
        Paths of the written files.
    """
    log = load(ego_path, gt_path, truth_path, features)
    return writers.write_all(out_dir, log_name(ego_path), log)


def load(
    ego_path: Path,
    gt_path: Path | None = None,
    truth_path: Path | None = None,
    features: list[str] | None = None,
) -> Log:
    """Cleans one log into memory. The UI calls this directly.

    Args:
        ego_path: Raw ego csv.
        gt_path: Raw gt csv, or None.
        truth_path: Simulator truth csv, or None.
        features: Features to check columns for. None skips the check.

    Returns:
        The cleaned log.
    """
    ego = convert.to_si(convert.to_code_names(reader.read_csv(ego_path), "ego"))
    gt = convert.to_si(convert.to_code_names(reader.read_csv(gt_path), "gt")) if gt_path else None
    grid = resample.common_grid(ego, gt)
    ego = resample.to_grid(ego, grid)
    gt = resample.to_grid(gt, grid) if gt is not None else None
    if features:
        reader.check_required(ego, features)

    log = Log(ego=ego, gt=gt, refs={"t": grid})
    if gt is not None:
        log.refs = refs.from_gt(ego, gt)
        log.tiers = {k: v for k, v in refs.REF_TIERS.items() if k in log.refs}
    if truth_path:
        truth = resample.to_grid(reader.read_csv(truth_path), grid)
        log.refs, log.tiers = refs.apply_truth(log.refs, log.tiers, truth)
    return log


def log_name(ego_path: Path) -> str:
    """Log name from the ego file name: ``circle-ego.csv`` → ``circle``.

    Args:
        ego_path: Raw ego csv.

    Returns:
        File stem without a trailing ``-ego``.
    """
    stem = Path(ego_path).stem
    return stem.removesuffix("-ego")
