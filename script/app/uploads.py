"""Turns browser uploads into files, then into cleaned logs. The only module that touches upload data."""

import base64
import csv
from pathlib import Path

import numpy as np

from script.log_loader.run import Log, load

# One upload as Dash gives it: (base64 data URL, file name). None when the box is empty.
Upload = tuple[str, str] | None

# Columns of the simulator closed-loop result file (FR-S6).
CLOSED_LOOP_COLUMNS: tuple[str, ...] = ("t", "T_driver_model", "T_EPS", "lateral_offset")


def to_path(upload: Upload, folder: Path) -> Path | None:
    """Writes one upload to ``folder`` so file-based code can read it.

    Args:
        upload: ``(contents, filename)`` from ``dcc.Upload``, or None.
        folder: Temporary folder for this run.

    Returns:
        Path of the written file, or None when nothing was uploaded.
    """
    if upload is None:
        return None
    contents, filename = upload
    data = base64.b64decode(contents.split(",", 1)[1])  # "data:text/csv;base64,<data>"
    path = Path(folder) / Path(filename).name  # .name: never write outside the folder
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


def load_pair(ego: Upload, gt: Upload, folder: Path, truth: Upload = None) -> Log | None:
    """Runs M12 on one ego log, its optional gt log and optional simulator truth.

    Args:
        ego: ego upload, or None.
        gt: gt upload, or None.
        folder: Temporary folder for this run.
        truth: Simulator truth upload, or None.

    Returns:
        The cleaned log, or None when there is no ego upload.
    """
    if ego is None:
        return None
    ego_path = to_path(ego, Path(folder) / "ego")
    gt_path = to_path(gt, Path(folder) / "gt")
    truth_path = to_path(truth, Path(folder) / "truth")
    return load(ego_path, gt_path, truth_path)


def read_parameters(path: Path | None) -> dict[str, float]:
    """Reads a ``parameter, value[, source]`` csv (reference parameters).

    Args:
        path: The csv, or None.

    Returns:
        Parameter name → value. Empty when ``path`` is None.

    Raises:
        ValueError: If a value is not a number, naming the parameter.
    """
    if path is None:
        return {}
    values = {}
    with Path(path).open(newline="") as f:
        for row in csv.DictReader(f):
            try:
                values[row["parameter"].strip()] = float(row["value"])
            except (KeyError, TypeError, ValueError):
                raise ValueError(f"{Path(path).name}: bad row {row}") from None
    return values


def read_closed_loop(path: Path | None) -> dict[str, np.ndarray]:
    """Reads the simulator closed-loop result file (``CLOSED_LOOP_COLUMNS``).

    Args:
        path: The csv, or None.

    Returns:
        Column name → values.

    Raises:
        ValueError: If there is no file, a column is missing, or a value is not a number.
    """
    if path is None:
        raise ValueError("no closed-loop file: upload <scenario>-closed-loop.csv from the simulator")
    with Path(path).open(newline="") as f:
        reader = csv.DictReader(f)
        missing = [c for c in CLOSED_LOOP_COLUMNS if c not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"{Path(path).name}: missing columns {', '.join(missing)}")
        try:
            rows = [[float(row[c]) for c in CLOSED_LOOP_COLUMNS] for row in reader]
        except ValueError:
            raise ValueError(f"{Path(path).name}: a value is not a number") from None
    data = np.array(rows, dtype=float).reshape(-1, len(CLOSED_LOOP_COLUMNS))
    return {c: data[:, i] for i, c in enumerate(CLOSED_LOOP_COLUMNS)}
