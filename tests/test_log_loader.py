import csv
from pathlib import Path

import numpy as np
import pandas as pd
import pytest

from vde.log_loader import (
    NOTICE_NO_CAMERA,
    NOTICE_NO_T_REQ,
    OUT_OF_SCOPE,
    REF_TIERS,
    SIGNALS,
    Tier,
    load_log,
    score,
)

DOCS = Path(__file__).parent.parent / "docs"


def signal_list():
    with open(DOCS / "motion-signal-list.csv", encoding="utf-8-sig", newline="") as f:
        next(f)  # the "Motion,,," group line
        return list(csv.DictReader(f))


def raw_log(duration=2.0):
    """A constant log with every listed signal, at its listed rate, NaN between samples."""
    t = np.round(np.arange(0, duration + 1e-9, 0.01), 2)
    frame = {"t": t}
    for row in signal_list():
        stride = 100 // int(row["rate_hz"])
        values = np.full(len(t), np.nan)
        values[::stride] = 1.0
        frame[row["signal"]] = values
    return pd.DataFrame(frame)


def test_signal_table_matches_the_csv_list():
    in_code = {(s.source, s.csv_name, s.unit, s.rate_hz) for s in SIGNALS}
    in_list = {(r["source"], r["signal"], r["unit"], int(r["rate_hz"])) for r in signal_list() if r["signal"] not in OUT_OF_SCOPE}
    assert in_code == in_list
    assert OUT_OF_SCOPE <= {r["signal"] for r in signal_list()}


def test_every_signal_and_ref_is_documented():
    doc = (DOCS / "signal-mapping.md").read_text(encoding="utf-8")
    for s in SIGNALS:
        assert f"| {s.csv_name} |" in doc and f"`{s.name}`" in doc
    for name in REF_TIERS:
        assert f"| `{name}` |" in doc
    for name in OUT_OF_SCOPE:
        assert name in doc


def test_units_are_converted_to_si():
    frame = raw_log()
    frame["Vehicle speed"] = frame["Vehicle speed"] * 36.0
    frame["Steering wheel angle"] = 180.0
    frame["Yaw rate, raw"] = 90.0
    frame["Road slope"] = frame["Road slope"] * 100.0
    frame["Front motor speed"] = 60.0
    log = load_log(frame)
    row = log.ego.iloc[50]
    assert row["v"] == pytest.approx(10.0)
    assert row["delta_sw"] == pytest.approx(np.pi)
    assert row["r"] == pytest.approx(np.pi / 2)
    assert row["theta_ecu"] == pytest.approx(np.pi / 4)
    assert row["w_m"] == pytest.approx(2 * np.pi)


def test_all_rates_land_on_one_100_hz_grid():
    log = load_log(raw_log())
    assert np.allclose(np.diff(log.ego.index), 0.01)
    assert log.ego.index.equals(log.gt.index)
    for slower_signal in log.ego["T_brk"], log.ego["v"]:
        assert slower_signal.iloc[:190].notna().all()


def test_continuous_signals_interpolate_and_discrete_signals_hold():
    frame = raw_log()
    frame["Vehicle speed"] = np.where(frame["Vehicle speed"].notna(), frame["t"] * 3.6, np.nan)
    frame["Standstill"] = np.where(frame["Standstill"].notna(), (frame["t"] >= 1.0) * 1.0, np.nan)
    log = load_log(frame)
    assert log.ego["v"].loc[0.51 - 1e-9:0.51 + 1e-9].iloc[0] == pytest.approx(0.51)
    assert set(log.ego["standstill"].dropna().unique()) == {0.0, 1.0}


def test_a_dropout_stays_nan_instead_of_being_interpolated():
    frame = raw_log(duration=3.0)
    frame.loc[(frame["t"] > 1.0) & (frame["t"] < 2.0), "Yaw rate, raw"] = np.nan
    r = load_log(frame).ego["r"]
    assert r.loc[1.2:1.8].isna().all()
    assert r.loc[0:1.0].notna().all()


def test_yaw_is_unwrapped_before_resampling():
    frame = raw_log()
    frame["Ego yaw"] = np.where(frame["t"] < 1.0, 179.0, -179.0)
    yaw = load_log(frame).gt["gt_yaw"]
    assert yaw.max() - yaw.min() == pytest.approx(np.deg2rad(2.0))


def test_ego_never_contains_gt_or_reference_data():
    log = load_log(raw_log())
    gt_names = {s.name for s in SIGNALS if s.source == "gt"}
    assert not gt_names & set(log.ego.columns)
    assert not any(c.endswith("_ref") or c.startswith("gt_") for c in log.ego.columns)
    assert gt_names == set(log.gt.columns)


def test_source_prefix_and_out_of_scope_and_unknown_columns():
    frame = raw_log().rename(columns={"Ego yaw rate": "gt: Ego yaw rate", "Vehicle speed": "ego: Vehicle speed"})
    frame["Mystery signal"] = 1.0
    log = load_log(frame)
    assert "gt_yaw_rate" in log.gt and "v" in log.ego
    assert log.unknown_columns == ["Mystery signal"]
    assert not any("arget" in c for c in list(log.gt.columns) + log.unknown_columns)


def test_refs_are_derived_from_gt():
    frame = raw_log()
    frame["Ego forward velocity"] = 20.0
    frame["Ego lateral velocity"] = 2.0
    frame["Ego yaw rate"] = 9.0
    frame["Yaw rate, raw"] = 10.0
    log = load_log(frame)
    row = log.refs.iloc[50]
    assert row["vy_ref"] == pytest.approx(2.0)
    assert row["beta_ref"] == pytest.approx(np.arctan(0.1))
    assert row["r_ref"] == pytest.approx(np.deg2rad(9.0))
    assert row["b_r_ref"] == pytest.approx(np.deg2rad(1.0))
    assert set(log.refs.columns) == set(REF_TIERS)


def test_beta_ref_is_nan_at_standstill():
    frame = raw_log()
    frame["Ego forward velocity"] = 0.0
    frame["Ego lateral velocity"] = 0.1
    assert load_log(frame).refs["beta_ref"].isna().all()


def test_simulator_truth_outranks_a_reference_derived_from_gt():
    frame = raw_log()
    frame["Ego roll"] = 10.0
    frame["Longitudinal acceleration, raw"] = 1.5
    t = frame["t"]
    truth = pd.DataFrame({"t": t, "bank_ref": 0.05, "ax_ref": 1.0, "T_driver_ref": 0.2, "hands_on_ref": (t >= 1.0) * 1.0})
    log = load_log(frame, truth=truth)
    row = log.refs.iloc[50]
    assert row["bank_ref"] == pytest.approx(0.05)
    assert row["T_driver_ref"] == pytest.approx(0.2)
    assert row["b_ax_ref"] == pytest.approx(0.5)
    assert set(log.refs["hands_on_ref"].dropna().unique()) == {0.0, 1.0}
    for name in "bank_ref", "ax_ref", "b_ax_ref", "T_driver_ref":
        assert log.ref_tiers[name] is Tier.REFERENCE
    assert log.ref_tiers["grade_ref"] is Tier.APPROXIMATE
    assert REF_TIERS["bank_ref"] is Tier.APPROXIMATE


def test_tiers_match_the_agreed_split():
    direct = {k for k, v in REF_TIERS.items() if v is Tier.REFERENCE}
    assert direct == {"vy_ref", "beta_ref", "r_ref", "b_r_ref"}
    for absent in ("T_driver_ref", "hands_on_ref"):
        assert absent not in REF_TIERS


def test_only_a_real_reference_can_pass_or_fail():
    assert score(Tier.REFERENCE, 0.1, 0.3) == "Pass"
    assert score(Tier.REFERENCE, -0.5, 0.3) == "Fail"
    assert score(Tier.APPROXIMATE, 99.0, 0.3) == "Approximate reference"
    assert score(Tier.APPROXIMATE, 0.0, 0.3) == "Approximate reference"
    assert score(Tier.NONE, 0.1, 0.3) == "No reference"
    assert score(Tier.REFERENCE, None, 0.3) == "No reference"
    assert score(Tier.REFERENCE, float("nan"), 0.3) == "No reference"


def test_baselines_are_kept_apart_from_refs():
    log = load_log(raw_log())
    assert set(log.baselines.columns) == {"grade_ecu", "T_driver_ecu"}
    assert not set(log.baselines.columns) & set(log.refs.columns)


def test_current_signal_list_runs_every_feature_with_notices():
    log = load_log(raw_log())
    for feature in "abcde":
        assert log.missing_columns(feature) == []
    assert log.notices("b") == [NOTICE_NO_CAMERA]
    assert log.notices("d") == [NOTICE_NO_T_REQ]
    assert log.notices("a") == log.notices("c") == log.notices("e") == []


def test_optional_columns_clear_the_notices():
    frame = raw_log()
    frame["c0"] = 0.0
    frame["c1"] = 0.0
    frame["T_req"] = 0.0
    log = load_log(frame)
    assert log.notices("b") == [] and log.notices("d") == []


def test_missing_required_column_is_reported():
    log = load_log(raw_log().drop(columns=["Steering motor torque"]))
    assert log.missing_columns("d") == ["T_EPS"]
    assert log.missing_columns("a") == []


def test_log_without_time_column_is_rejected():
    with pytest.raises(ValueError, match="time column"):
        load_log(raw_log().drop(columns=["t"]))
