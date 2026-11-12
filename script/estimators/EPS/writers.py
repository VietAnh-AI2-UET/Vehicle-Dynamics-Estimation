"""Writes the EPS parameters, the fit report and the predictions. The only module that writes files."""

from pathlib import Path
from typing import TYPE_CHECKING

from .column import Prediction

if TYPE_CHECKING:
    from .run import EpsResult


def write_all(out_dir: Path, result: "EpsResult") -> list[Path]:
    """Writes every output file of one run.

    Args:
        out_dir: Output folder, e.g. ``data/eps``.
        result: Result of ``run.identify``.

    Returns:
        Paths of the written files.
    """
    # TODO: mkdir, then the three writers below
    raise NotImplementedError


def write_parameters(result: "EpsResult", path: Path) -> None:
    """Writes ``eps-parameters.csv`` (``parameter, value``). None values are left out.

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    # TODO: J_c, B_c, k_tb, T_fric, tau_d, f_bw, delta_rate
    raise NotImplementedError


def write_fit_report(result: "EpsResult", path: Path) -> None:
    """Writes ``fit-report.csv`` (``parameter, value, std, residual_rms, note``).

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    # TODO: one row per parameter; tau_d note says "T_EPS to angle only" when input_signal is T_EPS
    raise NotImplementedError


def write_prediction(prediction: Prediction, path: Path) -> None:
    """Writes ``<name>-predicted.csv`` (``t, delta_sw_pred``).

    Args:
        prediction: Model output for one log.
        path: Output file.
    """
    # TODO: one row per sample
    raise NotImplementedError
