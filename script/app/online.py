"""Run online: tabs (b), (c), (e) from one Sidebar O run. Member B's pipeline does the work.

The app only builds the frames, steps ``vde.online_pipeline.OnlinePipeline`` once per 10 ms
frame and collects the output packets into arrays for the plots and tables.

- Ego frames come from Member B's reviewed simulator adapter (``benchmarks.member_a_adapter``),
  not from M12: it keeps the original sample times and validity the pipeline needs.
- M12 still loads the same files, only for the gt / truth references (FR-U8).
- Settings are Member B's experimental profile (``benchmarks.member_b_pipeline.experimental_config``);
  the sidebar thresholds replace the gate and hands-on values.
"""

import re
import tempfile
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.member_a_adapter import read_ego, read_nominal, simulator_manifest
from benchmarks.member_b_pipeline import experimental_config
from script.log_loader.run import load
from vde.driver_torque import DriverTorqueConfig
from vde.online_pipeline import OnlineConfig, OnlineFrame, OnlinePipeline

from . import figures, tables, uploads
from .uploads import Upload

# Nominal-set columns the pipeline needs. ``Iz`` may come from the measured file instead.
NOMINAL_KEYS: tuple[str, ...] = ("Cf0", "Cr0", "Iz")
DEFAULT_ONLINE_BACKEND = "integrated"


@dataclass
class Thresholds:
    """Sidebar O thresholds (FR-U5). Defaults: PRD FR-C1 gate, Member B's experimental hands-on.

    Attributes:
        gate_ay: Gate entry ``a_y_corr`` in m/s².
        gate_v: Gate entry speed in m/s.
        hands_on: Hands-on entry torque in N·m.
        hysteresis: Entry minus exit torque in N·m.
    """

    gate_ay: float = 1.0
    gate_v: float = 8.0
    hands_on: float = 0.5
    hysteresis: float = 0.25


@dataclass
class OnlineOutput:
    """What one Run online puts on tabs (b), (c), (e).

    Attributes:
        tabs: ``"b"`` / ``"c"`` / ``"e"`` → that panel's content (``callbacks.TabOutput``).
        error: Red error that blocked the run, shown on all three tabs. Empty = none.
    """

    tabs: dict = field(default_factory=dict)
    error: str = ""


def run_online(ego: Upload, gt: Upload, truth: Upload, reference: Upload, measured: Upload,
               nominal: Upload, nominal_from_a: dict | None, thresholds: Thresholds, *,
               backend: str = DEFAULT_ONLINE_BACKEND, imu_rate_hz: int = 100,
               handwheel: Upload = None, tilt: Upload = None) -> OnlineOutput:
    """Run online: Member B pipeline on one ego log, then plots and tables for (b), (c), (e).

    Args:
        ego: ego log upload (required, raw simulator export format).
        gt: gt log upload, or None.
        truth: Simulator truth signals upload, or None.
        reference: Reference parameters upload, or None.
        measured: Measured parameters upload (required: ``m, lf, lr, steering_ratio``).
        nominal: Nominal set override upload, or None. Wins over ``nominal_from_a``.
        nominal_from_a: ``{"Cf0", "Cr0", "Iz"}`` from the last Run (a), or None.
        thresholds: Sidebar thresholds.
        backend: Integrated B by default. Select legacy to run the earlier online pipeline.
        handwheel: Steering calibration from the same closed-loop simulator export.
        tilt: Optional road-tilt observations for the slow estimator.

    Returns:
        Content for the three panels, or only ``error`` when the run is blocked.
    """
    from .callbacks import TabOutput  # callbacks imports this module

    slow = None
    motion_rows = []
    slow_error = ""
    try:
        with tempfile.TemporaryDirectory() as tmp:
            folder = Path(tmp)
            if ego is None:
                raise ValueError("ego log is required")
            if measured is None:
                raise ValueError("measured parameters file is required (m, lf, lr, steering_ratio)")
            if backend not in ('legacy','simulation','bias_comparison','integrated','continuous'):
                raise ValueError('select a supported online backend')
            nominal_path, source = _nominal_file(nominal, nominal_from_a, folder)
            ego_path=uploads.to_path(ego, folder / 'member-b')
            measured_path=uploads.to_path(measured,folder)
            if backend in ('simulation','bias_comparison','integrated','continuous'):
                from .simulation_online import run_simulation
                from .simulation_scoring import exact_references
                options={'bias_comparison':True} if backend=='bias_comparison' else {}
                if backend=='integrated':options={'integrated':True}
                if backend=='continuous':options={'integrated':True,'continuity':True}
                run=run_simulation(
                    ego_path, measured_path, nominal_path, source, imu_rate_hz=imu_rate_hz,
                    handwheel_path=uploads.to_path(handwheel, folder / 'handwheel'),
                    hands_on_threshold_nm=thresholds.hands_on,
                    hands_off_threshold_nm=thresholds.hands_on - thresholds.hysteresis, **options)
                if tilt is not None:
                    if backend not in ("integrated", "continuous") or imu_rate_hz != 100:
                        slow_error = "Chọn B tích hợp hoặc B liên tục và mẫu gốc 100 Hz để chạy bộ tham số chậm."
                    else:
                        from .slow_upload import run_uploaded_slow
                        try:
                            slow = run | run_uploaded_slow(ego_path, measured_path, nominal_path,
                                uploads.to_path(tilt, folder / "road-tilt"), folder, run["t"])
                        except ValueError as err:
                            slow_error = str(err)
                # Estimator has finished. Only the scorer receives these files.
                gt_path = uploads.to_path(gt, folder/'score-gt')
                refs,tiers,reference_notes=exact_references(gt_path,
                    uploads.to_path(truth,folder/'score-truth'),run['t'])
                if slow is not None and gt_path is not None:
                    from .slow_upload import paired_motion_rows
                    gt_only = exact_references(gt_path, None, run["t"])[0] if truth else refs
                    motion_rows = paired_motion_rows(folder, run["t"], gt_only)
                camera=False
            else:
                run = _run_pipeline(ego_path,measured_path,nominal_path,source,thresholds)
                if tilt is not None:
                    slow_error = "Chọn B liên tục hoặc B tích hợp và mẫu gốc 100 Hz để dùng tệp độ nghiêng."
                log = uploads.load_pair(ego, gt, folder, truth)
                refs = {k: _on_grid(log.refs, k, run['t']) for k in log.refs if k != 't'}
                tiers=log.tiers;camera='c0' in log.ego and 'c1' in log.ego
                display_ego=log.ego
            ref = uploads.read_parameters(uploads.to_path(reference, folder))
            measured_values = uploads.read_parameters(uploads.to_path(measured, folder))
    except (ValueError, KeyError) as err:
        return OnlineOutput(error=_message(err))

    if backend in ('integrated','continuous'):
        from . import integrated_view
        state=TabOutput(figures=integrated_view.state_figures(run,refs),rows=integrated_view.state_table(run,refs,tiers),
            notice=integrated_view.notice(run,reference_notes))
    elif backend=='bias_comparison':
        from . import bias_view
        state=TabOutput(figures=bias_view.state_figures(run,refs),rows=bias_view.state_table(run,refs,tiers),
            notice=bias_view.notice(run,reference_notes))
    elif backend=='simulation':
        from . import simulation_view
        state=TabOutput(figures=simulation_view.state_figures(run,refs),rows=simulation_view.state_table(run,refs,tiers),
            notice=simulation_view.notice(run,reference_notes))
    else:
        state=TabOutput(figures=_state_figures(run,refs),rows=_state_rows(run,refs,tiers),notice=_state_notice(run,camera))
    if backend == 'legacy':
        driver = TabOutput(figures=_driver_figures(run, display_ego), rows=_driver_rows(run, refs),
                           notice=_driver_notice(run))
    else:
        from . import driver_view
        driver = TabOutput(figures=driver_view.plots(run, refs), rows=driver_view.rows(run, refs),
                           notice=driver_view.notice(run))
    slow_data = run if slow is None else slow
    slow_refs = _slow_references(slow_data, refs, ref, measured_values)
    slow_notice = _slow_notice(slow_data, source)
    if slow is not None and not all(k in refs for k in ("Cf_m_ref", "Cr_m_ref", "K_us_ref")):
        slow_notice += " Để chấm theo từng thời điểm, tải sim-truth có Cf_m_ref, Cr_m_ref và K_us_ref."
    return OnlineOutput(tabs={
        "b": state,
        "c": TabOutput(figures=_slow_figures(slow_data, slow_refs),
                       rows=_slow_rows(slow_data, slow_refs) + motion_rows,
                       notice=slow_notice, error=slow_error),
        "e": driver,
    })


def nominal_from_result(result) -> dict | None:
    """Nominal set of a Run (a) result, for Sidebar O. None when ``Cf0`` or ``Cr0`` is missing.

    Args:
        result: ``nominal.run.NominalResult``.

    Returns:
        ``{"Cf0", "Cr0", "Iz"}`` (``Iz`` may be None when measured only), or None.
    """
    n = result.nominal
    if n.Cf0 is None or n.Cr0 is None:
        return None
    return {"Cf0": n.Cf0, "Cr0": n.Cr0, "Iz": n.Iz}


# ---------- pipeline ----------

def _nominal_file(nominal: Upload, from_a: dict | None, folder: Path) -> tuple[Path, str]:
    """The nominal-set csv for Member B's reader, and where it came from (FR-U4)."""
    if nominal is not None:
        return uploads.to_path(nominal, folder / "nominal"), "override"
    if from_a:
        path = folder / "nominal-from-a.csv"
        rows = [f"{k},{from_a[k]!r}" for k in NOMINAL_KEYS if from_a.get(k) is not None]
        path.write_text("parameter,value\n" + "\n".join(rows) + "\n")
        return path, "from (a)"
    raise ValueError("no start values: run (a) with step-steer or sine-sweep logs, or upload a nominal set")


def _run_pipeline(ego_path: Path, measured_path: Path, nominal_path: Path, source: str,
                  thresholds: Thresholds) -> dict[str, np.ndarray]:
    """Steps Member B's pipeline over every ego frame. Returns one array per output field."""
    base = synthetic_settings("straight")
    manifest = simulator_manifest(session_id=ego_path.stem, coordinate_contract=base.ekf.coordinate_contract,
                                  vehicle_id="ui-vehicle", nominal_set_id=source)
    imported = read_nominal(measured_path, nominal_path, manifest)
    samples = list(read_ego(ego_path, manifest, imported))
    # A log that starts moving never gives M2 a standstill seed, so M3 would wait forever.
    standstill = samples[0].raw.ego.standstill
    start = "wait_for_seed" if standstill is not None and standstill.value is True else "immediate"
    config = _config(replace(base, nominal=imported.parameters, start_mode=start), thresholds)

    pipeline = OnlinePipeline(config)
    rows = [pipeline.step(OnlineFrame(s, manifest["session_id"])).as_dict() for s in samples]
    pick = {
        "t": lambda r: r["t"],
        "state_valid": lambda r: r["state"]["valid"],
        "beta": lambda r: r["state"]["beta_rad"],
        "vy": lambda r: r["state"]["vy_mps"],
        "r": lambda r: r["state"]["yaw_rate_radps"],
        "b_r": lambda r: r["state"]["yaw_bias_radps"],
        "gate": lambda r: r["gate"]["open"],
        "updated": lambda r: r["adaptation"]["updated"],
        "cf_m": lambda r: r["parameters"]["cf_over_m"],
        "cr_m": lambda r: r["parameters"]["cr_over_m"],
        "K_us": lambda r: r["parameters"]["kus_rad_per_mps2"],
        "fallback": lambda r: r["parameters"]["fallback_active"],
        "T_driver": lambda r: r["driver"]["torque_nm"],
        "hands_on": lambda r: r["driver"]["hands_on"],
    }
    run = {k: np.array([np.nan if f(r) is None else float(f(r)) for r in rows]) for k, f in pick.items()}
    run["reasons"] = _top_reasons(rows)
    run["start_mode"] = start
    run["update_count"] = rows[-1]["adaptation"]["update_count"] if rows else 0
    run["state_reasons"] = _counts(r["state"]["reason"] for r in rows)
    run["driver_reason"] = rows[-1]["driver"]["blocking_input"] or rows[-1]["driver"]["reason"] if rows else ""
    return run


def _config(state, thresholds: Thresholds) -> OnlineConfig:
    """Member B's experimental profile, with the sidebar's gate and hands-on thresholds."""
    config = experimental_config(state)
    entry = replace(config.temporal.entry, speed_threshold_mps=thresholds.gate_v,
                    ay_threshold_mps2=thresholds.gate_ay)
    temporal = replace(config.temporal, entry=entry,
                       exit_speed_threshold_mps=min(config.temporal.exit_speed_threshold_mps, thresholds.gate_v),
                       exit_ay_threshold_mps2=min(config.temporal.exit_ay_threshold_mps2, thresholds.gate_ay))
    old = config.driver
    driver = DriverTorqueConfig(thresholds.hands_on, thresholds.hands_on - thresholds.hysteresis,
                                old.max_age_s, old.max_skew_s, old.max_step_s)
    return replace(config, temporal=temporal, driver=driver, driver_actor="simulated_driver")


def _counts(values) -> dict[str, int]:
    out: dict[str, int] = {}
    for v in values:
        out[v] = out.get(v, 0) + 1
    return out


def _top_reasons(rows: list[dict]) -> list[tuple[str, int]]:
    """Prerequisite reasons, most frequent first."""
    counts = _counts(p for r in rows for p in r["prerequisites"])
    return sorted(counts.items(), key=lambda kv: -kv[1])


def _on_grid(refs: dict, name: str, t: np.ndarray) -> np.ndarray:
    """One M12 ref column on the pipeline's frame times."""
    return np.interp(t, refs["t"], refs[name], left=np.nan, right=np.nan)


def _message(err: Exception) -> str:
    """Member B's adapter speaks in contract terms; say what the user can fix."""
    text = str(err).strip("'\"")
    text = re.sub(re.escape(tempfile.gettempdir()) + r"/\S*/", "", text)  # temp folder → file name
    if "unexpected declared CSV schema" in text:
        return ("ego log: Member B's online pipeline only reads the raw simulator ego export "
                "(t + 42 columns, 10 ms grid). " + text)
    return text


# ---------- (b) State ----------

DEG = 180 / np.pi


def _state_figures(run: dict, refs: dict) -> list:
    t = run["t"]
    return [
        figures.estimate_vs_ref(t, run["beta"] * DEG, _ref(refs, "beta_ref", DEG), "β (°)"),
        figures.estimate_vs_ref(t, run["vy"], refs.get("vy_ref"), "v_y (m/s)"),
        figures.estimate_vs_ref(t, run["r"] * DEG, _ref(refs, "r_ref", DEG), "r (°/s)"),
        figures.estimate_vs_ref(t, run["b_r"] * DEG, _ref(refs, "b_r_ref", DEG), "b_r (°/s)"),
    ]


def _state_rows(run: dict, refs: dict, tiers: dict) -> list[dict]:
    beta = refs.get("beta_ref")
    b_r = refs.get("b_r_ref")
    return [
        tables.metric_row("β RMSE (°)", _rmse(run["beta"], beta, DEG), "≤ 0.3", 0.3, tiers.get("beta_ref")),
        tables.metric_row("v_y RMSE (m/s)", _rmse(run["vy"], refs.get("vy_ref")), "Not set", None,
                          tiers.get("vy_ref")),
        tables.metric_row("b_r error after convergence (°/s)", _final_error(run["b_r"], b_r, DEG),
                          "≤ 0.1", 0.1, tiers.get("b_r_ref")),
        *[tables.not_estimated_row(name) for name in ("φ_b", "θ_g", "b_ax", "b_ay")],
        tables.info_row("State valid", f"{_share(run['state_valid']):.0f} % of frames"),
    ]


def _state_notice(run: dict, camera: bool) -> str:
    parts = []
    if not camera:
        parts.append("Camera not in log: no c0, c1, camera-corrected observer disabled.")
    parts.append("Member B does not estimate φ_b, θ_g, b_ax, b_ay yet: those stay empty.")
    if run["start_mode"] == "immediate":
        parts.append("Log starts moving: M3 started without a standstill bias seed.")
    return " ".join(parts)


# ---------- (c) Slow ----------

def _slow_references(run, refs, ref, measured):
    """Use frame-aligned plant truth for adaptation. Older simulator exports only describe the starting vehicle."""
    cf, cr = _ratio_refs(ref, measured)
    scores = {}
    for key, static in (("Cf_m_ref", cf), ("Cr_m_ref", cr), ("K_us_ref", ref.get("K_us"))):
        if key in refs:
            scores[key] = refs[key]
        elif not run.get("slow_uploaded") and static is not None:
            scores[key] = _flat(static, run["t"])
    return scores


def _slow_figures(run: dict, refs: dict) -> list:
    t = run["t"]
    return [
        figures.flag_strip(t, run["gate"], "Gate open"),
        figures.estimate_vs_ref(t, run["cf_m"], refs.get("Cf_m_ref"), "Cf/m (N/rad/kg)"),
        figures.estimate_vs_ref(t, run["cr_m"], refs.get("Cr_m_ref"), "Cr/m (N/rad/kg)"),
        figures.estimate_vs_ref(t, run["K_us"] * DEG * 9.81, _ref(refs, "K_us_ref", DEG * 9.81), "K_us (°/g)"),
    ]


def _slow_rows(run: dict, refs: dict) -> list[dict]:
    rows = []
    for label, key, ref_key in (("Cf/m", "cf_m", "Cf_m_ref"), ("Cr/m", "cr_m", "Cr_m_ref"), ("K_us", "K_us", "K_us_ref")):
        indices = np.flatnonzero(np.isfinite(run[key]))
        stamp = indices[-1] if indices.size else None
        truth = refs.get(ref_key)
        target = truth[stamp] if stamp is not None and truth is not None and np.isfinite(truth[stamp]) else None
        rows.append(tables.row(label, _last(run[key]), target, 10))
    if run["update_count"] == 0:  # still the start values: nothing was adapted, so nothing to score
        rows = [r | {"Parameter": r["Parameter"] + " (start value, no update)", "Status": ""} for r in rows]
    detail = []
    if run.get("slow_uploaded"):
        detail = [
            tables.info_row("σ(Cf/m) · σ(Cr/m) [N/(rad·kg)]",
                            f"{run['sigma_cf'][-1]:.3g} · {run['sigma_cr'][-1]:.3g}"),
            tables.info_row("M5 mở, tổng thời gian", f"{np.count_nonzero(run['gate']) * .01:.2f} giây"),
        ]
        if run["first_applied_t"] is not None:
            detail.append(tables.info_row("Áp dụng bộ tham số đầu tiên", f"{run['first_applied_t']:.2f} giây"))
        if run.get("output_fit_updates"):
            detail.append(tables.info_row("Cập nhật có tinh chỉnh theo tốc độ quay và lực riêng ngang",
                                          str(run["output_fit_updates"])))
        if run["slow_gate_reasons"]:
            detail.append(tables.info_row("Lý do M5 đóng nhiều nhất", "; ".join(
                f"{reason} ({count} khung)" for reason, count in run["slow_gate_reasons"].most_common(2))))
    return rows + [
        tables.info_row("Gate open", f"{_share(run['gate']):.1f} % of frames"),
        tables.info_row("RLS updates", str(run["update_count"])),
    ] + detail


def _slow_notice(run: dict, source: str) -> str:
    text = f"Start values: {source}."
    if run.get("slow_uploaded"):
        if run["update_count"]:
            return (f"Đã ước lượng riêng từ các tệp mô phỏng vừa tải, {run['update_count']} lần cập nhật. "
                    "M3 dùng tham số danh định. σ là độ bất định có điều kiện.")
        if run["slow_source_reasons"]["qualified"] == 0:
            return ("Giữ tham số danh định. Thiếu đoạn nguồn đủ điều kiện hoặc hiệu chuẩn lúc đứng yên "
                    "cho gia tốc, tốc độ quay và độ nghiêng.")
        return "Giữ tham số danh định. M5 và các cửa sổ xác nhận chưa đủ điều kiện cho một lần cập nhật."
    if run.get('m6_locked') is True:
        return (text + " M6 LOCKED (M6 đang khóa ở đường chạy trạng thái). Để ước lượng phần (c), tải thêm "
                "tệp quan sát độ nghiêng mặt đường và chạy B liên tục hoặc B tích hợp ở 100 Hz.")
    if run["update_count"] == 0:
        reasons = ", ".join(name for name, _ in run["reasons"] if not name.startswith("driver_"))
        text += f" No RLS update: the gate never opened ({reasons}). Parameters stay at nominal."
    return text


def _ratio_refs(ref: dict, measured: dict) -> tuple[float | None, float | None]:
    """Reference ``Cf/m``, ``Cr/m``: stiffness (``Cf`` or ``Cf0``) over ``m`` (reference, else measured)."""
    m = ref.get("m", measured.get("m"))
    cf, cr = ref.get("Cf", ref.get("Cf0")), ref.get("Cr", ref.get("Cr0"))
    return (cf / m if cf and m else None), (cr / m if cr and m else None)


# ---------- (e) Driver ----------

def _driver_figures(run: dict, ego: dict) -> list:
    t = run["t"]
    overlay = {k: ego.get(k) for k in ("T_sens", "T_EPS", "T_driver_ecu")}
    return [
        figures.estimate_vs_ref(t, run["T_driver"], None, "T_driver (Nm)"),
        figures.overlay(ego["t"], overlay, "Torque (Nm)", note="T_driver_ecu: ECU baseline, not reference"),
        figures.flag_strip(t, run["hands_on"], "Hands-on"),
        figures.empty("Override · Unknown. Cần replay M10 có lệnh LKA đồng bộ."),
    ]


def _driver_rows(run: dict, refs: dict) -> list[dict]:
    return [
        tables.metric_row("T_driver RMSE (Nm)", _rmse(run["T_driver"], refs.get("T_driver_ref")),
                          "Report only", None, "Reference" if "T_driver_ref" in refs else None),
        tables.info_row("Hands-on detection delay", "Not evaluable"),
        tables.info_row("False hands-on rate", "Not evaluable"),
        tables.info_row("Driver estimate valid", f"{_share(~np.isnan(run['T_driver'])):.0f} % of frames"),
    ]


def _driver_notice(run: dict) -> str:
    if np.isnan(run["T_driver"]).all():
        return (f"No T_driver: {run['driver_reason']}. The log has no declared T_sens, T_EPS, T_aligning, "
                "so hands-on stays unknown (never 'off').")
    return ""


# ---------- small helpers ----------

def _ref(refs: dict, name: str, scale: float = 1.0):
    values = refs.get(name)
    return None if values is None else values * scale


def _flat(value: float | None, t: np.ndarray, scale: float = 1.0):
    return None if value is None else np.full_like(t, value * scale)


def _rmse(estimate: np.ndarray, ref: np.ndarray | None, scale: float = 1.0) -> float | None:
    """RMS error over frames where both exist."""
    if ref is None:
        return None
    ok = ~np.isnan(estimate) & ~np.isnan(ref)
    return float(np.sqrt(np.mean((estimate[ok] - ref[ok]) ** 2)) * scale) if ok.any() else None


def _final_error(estimate: np.ndarray, ref: np.ndarray | None, scale: float = 1.0) -> float | None:
    """|estimate − ref| averaged over the last 10 % of frames where both exist (after convergence)."""
    if ref is None:
        return None
    ok = np.flatnonzero(~np.isnan(estimate) & ~np.isnan(ref))
    if ok.size == 0:
        return None
    tail = ok[-max(1, ok.size // 10):]
    return float(np.mean(np.abs(estimate[tail] - ref[tail])) * scale)


def _last(values: np.ndarray) -> float | None:
    ok = values[~np.isnan(values)]
    return float(ok[-1]) if ok.size else None


def _share(flags: np.ndarray) -> float:
    """Percent of frames where ``flags`` is true (NaN counts as false)."""
    return float(np.mean(np.nan_to_num(flags.astype(float)) > 0) * 100) if flags.size else 0.0
