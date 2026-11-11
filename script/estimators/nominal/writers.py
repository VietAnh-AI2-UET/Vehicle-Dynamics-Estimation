"""Writes the nominal set, the fit report and the model predictions.

This is the only module that writes files.
"""

from pathlib import Path
from typing import TYPE_CHECKING

from .bicycle import Prediction

if TYPE_CHECKING:
    from .run import NominalResult, NominalSet


def write_all(out_dir: Path, result: "NominalResult") -> list[Path]:
    """Writes every output file of one run.

    Args:
        out_dir: Output folder, e.g. ``data/nominal``.
        result: Result of ``run.identify``.

    Returns:
        Paths of the written files.
    """
    # TODO: create out_dir; nominal-set.csv, fit-report.csv, <name>-predicted.csv per prediction
    written: list[Path] = []
    return written


def write_nominal_set(nominal: "NominalSet", path: Path) -> None:
    """Writes ``nominal-set.csv`` with columns ``parameter, value``.

    Values that are None are left out, so (b)(c)(e) never read a guess.

    Args:
        nominal: The nominal set.
        path: Output file.
    """
    # TODO: one row per non-None value of Cf0, Cr0, K_us, Iz
    return None


def write_fit_report(result: "NominalResult", path: Path) -> None:
    """Writes ``fit-report.csv`` with columns ``parameter, value, std, residual_rms, note``.

    The note holds "measured", "estimated" or the FR-A6 warning.

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    # TODO: rows from result.circle and result.transient
    return None


def write_prediction(prediction: Prediction, path: Path) -> None:
    """Writes ``<name>-predicted.csv`` with columns ``t, r_pred, vy_pred, ay_pred``, SI units.

    Args:
        prediction: Model output for one log.
        path: Output file.
    """
    # TODO: one row per sample
    return None


def _write_csv(header: list[str], rows: list[list], path: Path) -> None:
    """Writes a header and rows to a csv file.

    Args:
        header: Column names.
        rows: One list of values per row.
        path: Output file.
    """
    # TODO: csv.writer
    return None
