"""Writes the EPS parameters, the fit report and the predictions. The only module that writes files."""

import csv
from dataclasses import asdict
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
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = [out_dir / "eps-parameters.csv", out_dir / "fit-report.csv"]
    write_parameters(result, written[0])
    write_fit_report(result, written[1])
    for name, prediction in result.predictions.items():
        path = out_dir / f"{name}-predicted.csv"
        write_prediction(prediction, path)
        written.append(path)
    return written


def write_parameters(result: "EpsResult", path: Path) -> None:
    """Writes ``eps-parameters.csv`` (``parameter, value``). None values are left out.

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    values = asdict(result.column.params) | asdict(result.limits)
    _write_csv(["parameter", "value"], [[k, v] for k, v in values.items() if v is not None], path)


def write_fit_report(result: "EpsResult", path: Path) -> None:
    """Writes ``fit-report.csv`` (``parameter, value, std, residual_rms, note``).

    One row per parameter, then one ``residual_<log>`` row per log.

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    source = result.input_signal
    tau_note = "motor torque to angle only" if source == "T_EPS" else "request to angle"
    rows = []
    for name, value in asdict(result.column.params).items():
        note = f"column fit, input {source}"
        if name == "tau_d":
            note += f": {tau_note}"
        rows.append([name, value, result.column.std.get(name, ""), "", note])
    if result.limits.f_bw is not None:
        rows.append(["f_bw", result.limits.f_bw, "", "", f"sine sweep, input {source}"])
    rows.append(["delta_rate", result.limits.delta_rate, "", "", "max |delta_sw_dot| over all logs"])
    for log_name, rms in result.column.residual_rms.items():
        rows.append([f"residual_{log_name}", "", "", rms, f"delta_sw residual on {log_name} log"])
    _write_csv(["parameter", "value", "std", "residual_rms", "note"], rows, path)


def write_prediction(prediction: Prediction, path: Path) -> None:
    """Writes ``<name>-predicted.csv`` (``t, delta_sw_pred``).

    Args:
        prediction: Model output for one log.
        path: Output file.
    """
    _write_csv(["t", "delta_sw_pred"], [list(r) for r in zip(prediction.t, prediction.delta_sw)], path)


def _write_csv(header: list[str], rows: list[list], path: Path) -> None:
    """Writes a header and rows to a csv file.

    Args:
        header: Column names.
        rows: One list of values per row.
        path: Output file.
    """
    with Path(path).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        writer.writerows(rows)
