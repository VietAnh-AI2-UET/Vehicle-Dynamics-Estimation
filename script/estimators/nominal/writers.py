"""Writes the nominal set, the fit report and the model predictions.

This is the only module that writes files.
"""

import csv
from pathlib import Path
from typing import TYPE_CHECKING

from .bicycle import BicycleParams, Prediction, understeer_gradient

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
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = [out_dir / "nominal-set.csv", out_dir / "fit-report.csv"]
    write_nominal_set(result.nominal, written[0])
    write_fit_report(result, written[1])
    for name, prediction in result.predictions.items():
        path = out_dir / f"{name}-predicted.csv"
        write_prediction(prediction, path)
        written.append(path)
    return written


def write_nominal_set(nominal: "NominalSet", path: Path) -> None:
    """Writes ``nominal-set.csv`` with columns ``parameter, value``.

    Values that are None are left out, so (b)(c)(e) never read a guess.

    Args:
        nominal: The nominal set.
        path: Output file.
    """
    values = {"Cf0": nominal.Cf0, "Cr0": nominal.Cr0, "K_us": nominal.K_us, "Iz": nominal.Iz}
    _write_csv(["parameter", "value"], [[k, v] for k, v in values.items() if v is not None], path)


def write_fit_report(result: "NominalResult", path: Path) -> None:
    """Writes ``fit-report.csv`` with columns ``parameter, value, std, residual_rms, note``.

    The note holds "measured", "estimated" or the FR-A6 warning.

    Args:
        result: Result of ``run.identify``.
        path: Output file.
    """
    measured, circle, transient = result.measured, result.circle, result.transient
    rows: list[list] = []

    for name in ("m", "lf", "lr", "steering_ratio"):
        note = "measured"
        if name == "steering_ratio" and circle is not None and circle.ratio_warning:
            note = f"measured; {circle.ratio_warning}"
        rows.append([name, getattr(measured, name), "", "", note])
    if measured.Iz is not None:
        rows.append(["Iz", measured.Iz, "", "", "measured"])

    if transient is not None:
        rows.append(["Cf0", transient.Cf0, transient.std.get("Cf0", ""), "", "estimated (transient)"])
        rows.append(["Cr0", transient.Cr0, transient.std.get("Cr0", ""), "", "estimated (transient)"])
        if transient.Iz_estimated:
            rows.append(["Iz", transient.Iz, transient.std.get("Iz", ""), "", "estimated (transient)"])
        rows.append(["b_r", transient.offsets["b_r"], "", transient.residual_rms["r"], "estimated (yaw rate offset)"])
        rows.append(["b_ay", transient.offsets["b_ay"], "", transient.residual_rms["a_y"], "estimated (a_y offset)"])
        K_us_model = understeer_gradient(
            BicycleParams(
                m=measured.m, Iz=transient.Iz, lf=measured.lf, lr=measured.lr,
                Cf=transient.Cf0, Cr=transient.Cr0, steering_ratio=measured.steering_ratio,
            )
        )

    if circle is not None:
        note = "estimated (circle)"
        if transient is not None:
            note += f"; Cf0, Cr0 give {K_us_model:.6g}"
        rows.append(["K_us", circle.K_us, circle.K_us_std, circle.residual_rms, note])
    elif transient is not None:
        rows.append(["K_us", K_us_model, "", "", "derived from Cf0, Cr0"])

    _write_csv(["parameter", "value", "std", "residual_rms", "note"], rows, path)


def write_prediction(prediction: Prediction, path: Path) -> None:
    """Writes ``<name>-predicted.csv`` with columns ``t, r_pred, vy_pred, ay_pred``, SI units.

    Args:
        prediction: Model output for one log.
        path: Output file.
    """
    rows = [list(row) for row in zip(prediction.t, prediction.r, prediction.vy, prediction.a_y)]
    _write_csv(["t", "r_pred", "vy_pred", "ay_pred"], rows, path)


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
