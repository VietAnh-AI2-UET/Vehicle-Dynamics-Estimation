"""Isolate the local slow replay from UI and upstream M3 state."""

from collections import Counter
import csv
import gzip
import json
import os
import subprocess
import sys

import numpy as np

from .slow_upload_worker import ALGORITHM, ROOT
from .tables import info_row, output_error_pct


def paired_motion_rows(folder, t, gt):
    """Score the two worker predictions after estimation on common M5-open frames."""
    with gzip.open(folder / "uploaded-slow/estimate/motion.csv.gz", "rt", newline="", encoding="utf-8") as stream:
        trace = list(csv.DictReader(stream))
    if not np.array_equal(t, [float(row["t"]) for row in trace]):
        raise ValueError("Motion replay and ego timestamps differ")
    gate = np.array([row["gate_open"] == "True" and row["score_valid"] == "True" for row in trace])
    applied = np.array([int(row["applied_version"]) > 0 for row in trace])
    rows = []
    for signal, ref in (("r", "r_ref"), ("vy", "vy_ref"), ("ay_corr", "ay_ref")):
        if ref not in gt:
            continue
        nominal, learned = (np.array([float(row[key] or "nan") for row in trace])
                            for key in ("nominal_" + signal, "raw_" + signal))
        paired = gate & np.isfinite(nominal) & np.isfinite(learned) & np.isfinite(gt[ref])
        for label, mask in (("M5 mở", paired), ("M5 mở sau cập nhật", paired & applied)):
            errors = [output_error_pct(values[mask], gt[ref][mask]) for values in (nominal, learned)]
            value = (f"{errors[0]:.2f}% → {errors[1]:.2f}% ({mask.sum()} mẫu)"
                     if np.isfinite(errors).all() else f"Không chấm được ({mask.sum()} mẫu)")
            rows.append(info_row(f"{signal} · {label} · danh định → cập nhật", value))
    return rows


def run_uploaded_slow(ego, measured, nominal, tilt, folder, expected_t):
    if not (ALGORITHM / "inertia_witness.py").is_file():
        raise ValueError("Chưa có bộ thuật toán tham số chậm cục bộ trong thư mục dự án.")
    output = folder / "uploaded-slow"
    args = [sys.executable, "-B", "-X", "utf8", "-m", "script.app.slow_upload_worker",
            *map(str, (ego, measured, nominal, tilt, output))]
    # Long 100 Hz manoeuvres need proportionally more replay time.
    timeout = max(240, len(expected_t) * .08)
    try:
        process = subprocess.run(args, cwd=ROOT, capture_output=True, encoding="utf-8",
                                 timeout=timeout, env=dict(os.environ, OPENBLAS_NUM_THREADS="1"),
                                 creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    except subprocess.TimeoutExpired:
        raise ValueError("Lượt ước lượng tham số chậm vượt thời gian xử lý cho phép.") from None
    if process.returncode:
        message = process.stderr.strip().splitlines()
        if message and message[0] != "Traceback (most recent call last):":
            raise ValueError(message[-1])
        raise ValueError("Không chạy được bộ thuật toán tham số chậm cục bộ. Kiểm tra tệp đầu vào và mã đã xác minh.")

    estimate = output / "estimate"
    with gzip.open(estimate / "parameters.csv.gz", "rt", encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if not np.array_equal([float(row["t"]) for row in rows], expected_t):
        raise ValueError("Không khớp dấu thời gian giữa kết quả tham số chậm và tệp ego.")
    receipts = [json.loads(line) for line in (estimate / "receipts.jsonl").read_text(encoding="utf-8").splitlines()]
    gate = np.array([row["gate_open"] == "True" for row in rows])
    updated = np.array([row["raw_updated"] == "True" for row in rows])
    if np.any(updated & ~gate) or not np.array_equal(np.flatnonzero(updated), [p["issued_tick"] for p in receipts]):
        raise ValueError("Không khớp dữ liệu xác nhận điều kiện cập nhật M5.")
    result = {name: np.array([float(row["raw_" + field]) for row in rows]) for name, field in
              (("cf_m", "Cf_m"), ("cr_m", "Cr_m"), ("K_us", "K_us"),
               ("sigma_cf", "sigma_cf"), ("sigma_cr", "sigma_cr"))}
    result.update(gate=gate, updated=updated, update_count=len(receipts), slow_uploaded=True,
                  output_fit_updates=sum("output_error_refinement" in receipt for receipt in receipts),
                  first_applied_t=float(expected_t[receipts[0]["first_applied_tick"]])
                  if receipts and receipts[0]["first_applied_tick"] < len(rows) else None,
                  slow_gate_reasons=Counter(r["gate_reason"] for r in rows if r["gate_open"] == "False"),
                  slow_source_reasons=Counter(r["input_reason"] for r in rows),
                  slow_adaptation_reasons=Counter(r["raw_reason"] for r in rows))
    return result
