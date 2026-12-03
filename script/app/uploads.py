"""Turns browser uploads into files, then into cleaned logs. The only module that touches upload data."""

import base64
import csv
import io
from pathlib import Path

import numpy as np

from script.log_loader.run import Log, load
from script.sim.join import SEGMENT_COLUMN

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


def split_segments(upload: Upload, kind: str = "ego") -> list[Upload]:
    """Cuts one drive log at each change of its ``Segment`` column, one upload per piece.

    The car's motion jumps where the simulator joined two segments, so the filter must
    restart its motion state there. The ``Segment`` column is dropped from each piece.

    Args:
        upload: ``(contents, filename)`` of one joined log, or None.
        kind: Log kind for the piece names: ``"ego"``, ``"gt"`` or ``"sim-truth"``.

    Returns:
        ``(contents, "<segment>-<kind>.csv")`` per piece, in file order. A log without a
        ``Segment`` column is one piece, returned unchanged. None gives an empty list.
    """
    if upload is None:
        return []
    contents, filename = upload
    text = base64.b64decode(contents.split(",", 1)[1]).decode()
    rows = list(csv.reader(io.StringIO(text)))
    if not rows or SEGMENT_COLUMN not in rows[0]:
        return [upload]
    col = rows[0].index(SEGMENT_COLUMN)
    header = rows[0][:col] + rows[0][col + 1:]
    pieces: list[tuple[str, list[list[str]]]] = []
    for row in rows[1:]:
        if not row:
            continue
        if not pieces or pieces[-1][0] != row[col]:
            pieces.append((row[col], []))
        pieces[-1][1].append(row[:col] + row[col + 1:])
    out = []
    for name, body in pieces:
        buf = io.StringIO()
        csv.writer(buf, lineterminator="\n").writerows([header, *body])
        data = base64.b64encode(buf.getvalue().encode()).decode()
        out.append((f"data:text/csv;base64,{data}", f"{name}-{kind}.csv"))
    return out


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
