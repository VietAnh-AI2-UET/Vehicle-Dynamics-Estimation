"""Tab (c) ego reader: accepts the optional LKA overlay column, still rejects any other extra column."""
import csv
import importlib.util
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location(
    "bank_m3_io", ROOT / "script/slow_runtime/state-b-guard-research/benchmarks/bank_m3_io.py")
io = importlib.util.module_from_spec(spec)
spec.loader.exec_module(io)
EGO = ROOT / "data/sim/lane_keep/lane_keep-ego.csv"


def _with_extra(tmp_path, column):
    if not EGO.exists():
        pytest.skip("data/sim not generated")
    rows = list(csv.DictReader(EGO.open(newline="", encoding="utf-8")))[:5]
    path = tmp_path / "ego.csv"
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=[*rows[0], column])
        writer.writeheader()
        writer.writerows(r | {column: "0.1"} for r in rows)
    return path


def test_lka_overlay_column_is_ignored(tmp_path):
    assert len(list(io.samples(_with_extra(tmp_path, io.LKA_OVERLAY), "x", None))) == 5


def test_any_other_extra_column_is_still_rejected(tmp_path):
    with pytest.raises(ValueError, match="unexpected ego schema"):
        next(io.samples(_with_extra(tmp_path, "beta_ref"), "x", None))
