"""Milestone 5C: offline fixed-observation diagnostics, never runtime inputs.

python -m benchmarks.m6_cf_step_diagnosis --output .internal-reports/2026-11-12-m6-milestone-5c-cf-step-diagnosis.json

First capture the unchanged causal pipeline and its actual RLS acceptance mask.
Only after capture returns may scorers and offline substitutions read references.
The extended scenario has its own causal M2/M3/M5/RLS instances.
"""

import argparse
from collections import Counter
from dataclasses import asdict, dataclass, replace
import hashlib
import json
from math import atan2, pi, sin
from pathlib import Path

import numpy as np

from .m3_end_to_end import synthetic_settings
from .m3_validation import plant_step
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayRunner
from .m6_demo import rls_settings
from .m6_dual_comparison import CF_AFTER, STEP_T, sensor_stream, tracking_event
from .m6_integrated_simulation import (
    AY_BIAS, DT, GYRO_BIAS, CorrectedYawDerivative, aligned_observation,
    calibrated_ay, plant_measurements,
)
from vde.bias_removal import Signal
from vde.excitation_richness import NominalGeometry, physical_design
from vde.parameter_rls import CorneringRLS


PRIOR_5B = Path(".internal-reports/2026-11-12-m6-milestone-5b-comparison-summary.json")
VARIANTS = ("baseline_replay", "reference_vy_only", "reference_r_only",
            "reference_yaw_interval_only", "reference_yaw_endpoint_only",
            "combined_reference_vy_r_endpoint")


@dataclass(frozen=True)
class CapturedFrame:
    mapped: object
    observation: object
    derivative: object
    raw_yaw: Signal
    result: object
    phase: str


@dataclass(frozen=True)
class Capture:
    frames: tuple
    # Opaque sidecar until capture_causal has returned. Never read by pipeline.
    references: tuple
    initial: dict


def capture_causal(stream=None):
    """No reference field is accessed while computing authorization or RLS."""
    settings = synthetic_settings("straight")
    runner = M5ReplayRunner(settings, *experimental_settings(), allow_test_ay_correction=True)
    estimator = CorneringRLS(settings.nominal, rls_settings())
    derivative = CorrectedYawDerivative()
    initial = asdict(estimator.result())
    frames, references = [], []
    for phase, sample, opaque_reference in (sensor_stream("cf_step_10pct") if stream is None else stream):
        outcome = runner.step(sample, corrected_ay=calibrated_ay(sample))
        mapped = outcome.m5
        target = derivative.update(mapped.frame, mapped.yaw_mode)
        observation, _ = aligned_observation(mapped, target)
        result = estimator.update(mapped, observation)
        frames.append(CapturedFrame(mapped, observation, target, sample.raw.ego.r, result, phase))
        references.append(opaque_reference)
    return Capture(tuple(frames), tuple(references), initial)


def identity(frame, mapped=None, observation=None):
    """Exact frame/epoch plus original source and derivative support identities."""
    mapped = frame.mapped if mapped is None else mapped
    observation = frame.observation if observation is None else observation
    return dict(frame_id=asdict(mapped.frame.frame_id), m3_epoch=mapped.frame.m3_epoch,
                t=mapped.frame.t, source_times=observation.source_times,
                yaw_target_source_t=observation.yaw_accel.source_t,
                derivative_support=frame.derivative.support)


def identities_digest(identities):
    return hashlib.sha256(json.dumps(identities, sort_keys=True).encode()).hexdigest()


def reference_index(capture):
    return {f.mapped.frame.t: r for f, r in zip(capture.frames, capture.references)}


def reference_targets(frame, references):
    """Use original derivative source times, with no processing-time fallback."""
    t0, t1 = frame.derivative.support
    return ((references[t1]["r"]-references[t0]["r"])/(t1-t0),
            references[t1]["yaw_accel"])


def offline_inputs(frame, references, variant):
    """Copy captured records AFTER the live adapter/gate has finished.

    Only selected numeric values change; all metadata and M5 decisions remain
    captured. No call to the adapter, M3, M2, or live gate occurs here.
    """
    if variant not in VARIANTS:
        raise ValueError("unknown offline variant")
    mapped, obs = frame.mapped, frame.observation
    if variant in ("reference_vy_only", "combined_reference_vy_r_endpoint"):
        vy = mapped.vy
        mapped = replace(mapped, vy=replace(vy, signal=replace(vy.signal,
                         value=references[vy.signal.source_t]["vy"])))
    if variant in ("reference_r_only", "combined_reference_vy_r_endpoint"):
        yaw = mapped.frame.r_corr
        mapped = replace(mapped, frame=replace(mapped.frame, r_corr=replace(yaw,
                         signal=replace(yaw.signal, value=references[yaw.signal.source_t]["r"]))))
    if variant in ("reference_yaw_interval_only", "reference_yaw_endpoint_only",
                   "combined_reference_vy_r_endpoint"):
        mean, endpoint = reference_targets(frame, references)
        obs = replace(obs, yaw_accel=replace(obs.yaw_accel,
                      value=mean if variant == "reference_yaw_interval_only" else endpoint))
    return mapped, obs


def stats(values):
    a = np.asarray(values, dtype=float)
    if not len(a):
        return dict(n=0)
    return dict(n=len(a), mean=float(a.mean()), rms=float(np.sqrt(np.mean(a*a))),
                std=float(a.std()), min=float(a.min()), max=float(a.max()),
                max_abs=float(np.abs(a).max()))


def score_trajectory(capture, trajectory):
    post = [(f, r, result) for f, r, result in zip(capture.frames, capture.references, trajectory)
            if f.mapped.frame.t >= STEP_T]
    errors = np.array([np.array(result["theta"])-ref["ratios"] for _, ref, result in post])
    relative = np.array([err/ref["ratios"] for err, (_, ref, _) in zip(errors, post)])
    pre = next(result for f, result in reversed(list(zip(capture.frames, trajectory)))
               if f.mapped.frame.t < STEP_T)
    true_cr = post[-1][1]["ratios"][1]
    return dict(post_step_frames=len(post), post_step_interval_s=[STEP_T, post[-1][0].mapped.frame.t],
                before_step=pre, final=trajectory[-1],
                final_signed_error=errors[-1].tolist(),
                final_signed_relative_error_pct=(100*relative[-1]).tolist(),
                final_absolute_relative_error_pct=(100*np.abs(relative[-1])).tolist(),
                post_step_signed_error_mean=errors.mean(axis=0).tolist(),
                post_step_ratio_rmse=np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                post_step_signed_relative_error_mean_pct=(100*relative.mean(axis=0)).tolist(),
                cr_post_step_change=trajectory[-1]["theta"][1]-pre["theta"][1],
                cr_post_step_change_pct_of_true=100*(trajectory[-1]["theta"][1]-pre["theta"][1])/true_cr)


def replay_variant(capture, variant, references=None):
    references = reference_index(capture) if references is None else references
    estimator = CorneringRLS(synthetic_settings("straight").nominal, rls_settings())
    intended, actual, rejections, trajectory = [], [], [], []
    for frame in capture.frames:
        mapped, obs = frame.mapped, frame.observation
        if frame.result.updated:
            intended.append(identity(frame))
            mapped, obs = offline_inputs(frame, references, variant)
        else:
            # Force no additional candidates beyond the ORIGINAL accepted mask.
            # On reproduced 5B this is exactly the original closed-gate mask.
            mapped = replace(mapped, decision=replace(mapped.decision, gate_open=False))
        result = estimator.update(mapped, obs)
        if result.updated:
            actual.append(identity(frame, mapped, obs))
        elif frame.result.updated:
            rejections.append(dict(identity=identity(frame), reason=result.reason.value))
        trajectory.append(asdict(result))
    return dict(variant=variant, initial=asdict(CorneringRLS(synthetic_settings("straight").nominal,
                rls_settings()).result()), intended_observation_identities=intended,
                actual_observation_identities=actual, identical_acceptance_mask=intended == actual,
                intended_mask_sha256=identities_digest(intended), actual_mask_sha256=identities_digest(actual),
                rejected_intended_candidates=rejections, accepted_updates=len(actual),
                post_step_accepted_updates=sum(i["t"] >= STEP_T for i in actual),
                scores=score_trajectory(capture, trajectory), trajectory=trajectory)


def suspect_measurements(capture):
    references = reference_index(capture)
    by_time = {f.mapped.frame.t: f for f in capture.frames}
    nominal = synthetic_settings("straight").nominal
    geometry = NominalGeometry(nominal.lf_m, nominal.lr_m, nominal.inertia_kgm2/nominal.mass_kg)
    sigma = np.sqrt(rls_settings().measurement_variances)
    records = []
    crossing = []
    for f in capture.frames:
        if f.derivative.support:
            t0, t1 = f.derivative.support
            if t0 < STEP_T <= t1:
                crossing.append(dict(frame_id=asdict(f.mapped.frame.frame_id), support=[t0, t1],
                                     step_at_endpoint=t1 == STEP_T, accepted=f.result.updated))
        if not f.result.updated:
            continue
        mapped, obs, d = f.mapped, f.observation, f.derivative
        frame = mapped.frame
        ref = references[frame.t]
        t0, t1 = d.support
        mean, endpoint = reference_targets(f, references)
        raw_mean = (by_time[t1].raw_yaw.value-by_time[t0].raw_yaw.value)/(t1-t0)
        phi = physical_design(frame.v.signal.value, mapped.vy.signal.value,
                              frame.delta_road.signal.value, frame.r_corr.signal.value, geometry)
        residual = np.array([obs.ay_corr.value, obs.yaw_accel.value])-phi @ ref["ratios"]
        truth_phi = physical_design(frame.v.signal.value, ref["vy"], frame.delta_road.signal.value,
                                    ref["r"], geometry)
        plant_residual = np.array([ref["ay"], endpoint])-truth_phi @ ref["ratios"]
        af_small = frame.delta_road.signal.value-(ref["vy"]+geometry.lf_m*ref["r"])/15.
        ar_small = -(ref["vy"]-geometry.lr_m*ref["r"])/15.
        af_geo = frame.delta_road.signal.value-atan2(ref["vy"]+geometry.lf_m*ref["r"], 15.)
        ar_geo = -atan2(ref["vy"]-geometry.lr_m*ref["r"], 15.)
        records.append(dict(identity=identity(f), period="pre_step" if frame.t < STEP_T else "post_step",
            straddles_step=t0 < STEP_T <= t1,
            vy_error_mps=mapped.vy.signal.value-references[mapped.vy.signal.source_t]["vy"],
            corrected_yaw_error_radps=frame.r_corr.signal.value-references[frame.r_corr.signal.source_t]["r"],
            applied_offset_radps=frame.r_corr.correction.offset,
            applied_offset_error_radps=frame.r_corr.correction.offset-GYRO_BIAS,
            offset_delta_radps=d.offset_delta, offset_slew_radps2=d.offset_slew_radps2,
            derivative_offset_contribution_radps2=-d.offset_slew_radps2,
            raw_yaw_derivative_radps2=raw_mean, corrected_yaw_derivative_radps2=obs.yaw_accel.value,
            derivative_algebra_error_radps2=obs.yaw_accel.value-(raw_mean-d.offset_slew_radps2),
            true_interval_mean_radps2=mean, true_endpoint_radps2=endpoint,
            interval_minus_endpoint_radps2=mean-endpoint,
            corrected_derivative_minus_true_mean_radps2=obs.yaw_accel.value-mean,
            corrected_derivative_minus_endpoint_radps2=obs.yaw_accel.value-endpoint,
            planted_lateral_residual_mps2=float(residual[0]), planted_yaw_residual_radps2=float(residual[1]),
            planted_weighted_residual_l2=float(np.linalg.norm(residual/sigma)),
            truth_small_angle_lateral_residual_mps2=float(plant_residual[0]),
            truth_small_angle_yaw_residual_radps2=float(plant_residual[1]),
            front_small_minus_geometric_slip_rad=af_small-af_geo,
            rear_small_minus_geometric_slip_rad=ar_small-ar_geo))
    summary = {}
    for period in ("pre_step", "post_step"):
        selected = [r for r in records if r["period"] == period]
        keys = [k for k in records[0] if k not in ("identity", "period", "straddles_step")]
        summary[period] = {k: stats([r[k] for r in selected]) for k in keys}
    return dict(selection="original actual accepted RLS observations only",
                residual_convention="y - Phi @ planted_theta; native channels reported separately",
                weighted_convention="L2 of [lateral/sqrt(R_ay), yaw/sqrt(R_yaw)]; dimensionless; R=(0.04,0.04) in native squared units",
                step_crossing_definition="t0 < 8 <= t1, including step exactly at endpoint",
                derivative_intervals_crossing_step=crossing, summary=summary, accepted_frame_measurements=records)


def summarize_capture(capture):
    rows, opens = [], 0
    for f, reference in zip(capture.frames, capture.references):
        mapped = f.mapped
        if mapped.frame.t >= STEP_T:
            opens += int(mapped.decision.gate_open)
        rows.append(dict(t=mapped.frame.t, phase=f.phase, frame_id=asdict(mapped.frame.frame_id),
                         m3_epoch=mapped.frame.m3_epoch, gate_decision=asdict(mapped.decision),
                         vy=asdict(mapped.vy) if mapped.vy else None,
                         raw_yaw=asdict(f.raw_yaw), r_corr=asdict(mapped.frame.r_corr),
                         ay_corr=asdict(mapped.frame.ay_corr), v=asdict(mapped.frame.v),
                         delta_road=asdict(mapped.frame.delta_road),
                         observation=asdict(f.observation) if f.observation else None,
                         yaw_derivative=asdict(f.derivative), rls=asdict(f.result),
                         post_step_gate_open_s=opens*DT, reference_scoring_only=reference))
    accepted = [identity(f) for f in capture.frames if f.result.updated]
    post = [f for f in capture.frames if f.mapped.frame.t >= STEP_T]
    scores = score_trajectory(capture, [asdict(f.result) for f in capture.frames])
    checkpoint_scores = {}
    for second in (8., 10., 12., 15., 18., 20., 22., 24.):
        row = next((r for r in rows if r["t"] == second), None)
        if row:
            checkpoint_scores[str(second)] = dict(theta=row["rls"]["theta"],
                signed_relative_error_pct=(100*(np.array(row["rls"]["theta"])-row["reference_scoring_only"]["ratios"])
                    /row["reference_scoring_only"]["ratios"]).tolist(),
                post_step_gate_open_s=row["post_step_gate_open_s"], updates=row["rls"]["update_count"])
    exposure_row = next((r for r in rows if r["post_step_gate_open_s"] >= 10.-1e-12), None)
    return dict(initial=capture.initial, scores=scores, total_frames=len(rows),
                accepted_observation_identities=accepted, accepted_mask_sha256=identities_digest(accepted),
                accepted_updates=len(accepted), post_step_accepted_updates=sum(f.result.updated for f in post),
                gate_open_frames=sum(f.mapped.decision.gate_open for f in capture.frames),
                post_step_gate_open_s=opens*DT, elapsed_since_step_s=rows[-1]["t"]-STEP_T,
                gate_reasons=dict(Counter(f.mapped.decision.reason.value for f in capture.frames)),
                post_step_gate_reasons=dict(Counter(f.mapped.decision.reason.value for f in post)),
                post_step_m6_reasons=dict(Counter(f.result.reason.value for f in post)),
                exposure_convention="0.01 s per gate-open tick, same counting convention as 5B; elapsed wall time is scenario time",
                reached_10s_gate_open_at=exposure_row["t"] if exposure_row else None,
                updates_at_10s_gate_open=exposure_row["rls"]["update_count"] if exposure_row else None,
                tracking_10pct=tracking_event(rows, "rls", .10),
                persistence_rule="both absolute relative errors <=10% continuously for 1.0 s scenario wall span, with >=1 post-step update",
                checkpoints=checkpoint_scores, trace=rows)


def verify_5b(capture, prior_path=PRIOR_5B):
    """Fail closed on a baseline discrepancy before interpreting substitutions."""
    if prior_path is None or not Path(prior_path).is_file():
        raise ValueError("5B JSON required to verify reproduction before diagnostics")
    raw = Path(prior_path).read_bytes()
    original = next(s for s in json.loads(raw)["scenarios"] if s["case"] == "cf_step_10pct")
    discrepancies = []
    if len(original["trace"]) != len(capture.frames):
        discrepancies.append("frame count differs")
    for old, f in zip(original["trace"], capture.frames):
        d = f.mapped.decision
        if (old["t"] != f.mapped.frame.t or old["gate_open"] != d.gate_open
                or old["gate_reason"] != d.reason.value or old["observation_added"] != d.observation_added):
            discrepancies.append(dict(t=old["t"], field="gate_or_frame"))
        new_result = json.loads(json.dumps(asdict(f.result)))
        if old["rls"] != new_result:
            discrepancies.append(dict(t=old["t"], field="full_RLS_state_or_acceptance"))
    result = dict(source=str(Path(prior_path)), source_sha256=hashlib.sha256(raw).hexdigest(),
                  exact_all_frame_rls_theta_covariance_count_reason_and_mask=not discrepancies,
                  exact_gate_decisions=not any(isinstance(d, dict) and d["field"] == "gate_or_frame" for d in discrepancies),
                  discrepancies=discrepancies)
    if discrepancies:
        raise ValueError("5B reproduction discrepancy; stop before variants: "+str(result))
    return result


def extended_sensor_stream(end_s=24.):
    """Original sensors through t=11, then continue the same steering pulses.

    Plant references are used only inside this sensor producer to continue the
    simulated plant. They are never passed as estimator/gate inputs.
    """
    if end_s < 15. or abs(end_s/DT-round(end_s/DT)) > 1e-8:
        raise ValueError("end_s must be >=15 and on the original 0.01 s grid")
    for phase, sample, ref in sensor_stream("cf_step_10pct"):
        yield phase, sample, ref
        if sample.raw.t == 11.:
            break
    state = np.array([ref["vy"], ref["r"]])
    nominal = synthetic_settings("straight").nominal
    planted = replace(nominal, cf_n_per_rad=CF_AFTER)

    def continued_steering(t):
        return .04*sin(2*pi*(t-5.))**2

    template = sample
    for n in range(1101, round(end_s/DT)+1):
        t = round(n*DT, 8)
        state = plant_step(state, continued_steering(t-DT), planted)
        delta = continued_steering(t)
        ay, rdot = plant_measurements(state, delta, planted)
        speed = Signal(15., True, t)
        ego = replace(template.raw.ego, t=t, standstill=Signal(False, True, t), v=speed,
                      r=Signal(float(state[1])+GYRO_BIAS, True, t), wheels=(speed,)*4)
        raw = replace(template.raw, frame_id=replace(template.raw.frame_id, cycle_id=n), t=t, ego=ego,
                      ax=Signal(-float(state[0]*state[1]), True, t), ay=Signal(ay+AY_BIAS, True, t))
        current = replace(template, raw=raw, steering_wheel_angle=Signal(delta*nominal.steering_ratio, True, t))
        yield "continued_transient", current, dict(vy=float(state[0]), r=float(state[1]), ay=ay, yaw_accel=rdot,
              ratios=[planted.cf_n_per_rad/planted.mass_kg, planted.cr_n_per_rad/planted.mass_kg])


def run_diagnosis(prior_path=PRIOR_5B, extended_end_s=24.):
    capture = capture_causal()  # Complete causal run FIRST, including mask.
    reproduction = verify_5b(capture, prior_path)
    baseline = summarize_capture(capture)
    variants = {name: replay_variant(capture, name) for name in VARIANTS}
    replay = variants["baseline_replay"]
    if replay["trajectory"] != [asdict(f.result) for f in capture.frames]:
        raise AssertionError("fixed-mask baseline replay differs from causal baseline")
    for variant in variants.values():
        scores = variant["scores"]
        scores["cr_final_signed_error_delta_vs_baseline"] = scores["final_signed_error"][1]-baseline["scores"]["final_signed_error"][1]
        scores["cr_post_step_change_delta_vs_baseline"] = scores["cr_post_step_change"]-baseline["scores"]["cr_post_step_change"]
    frozen = dict(theta=capture.initial["theta"], updated=False)
    frozen_trajectory = [dict(frozen) for _ in capture.frames]
    frozen_reference = dict(accepted_updates=0, scores=score_trajectory(capture, frozen_trajectory),
                            trajectory=frozen_trajectory)
    extended_capture = capture_causal(extended_sensor_stream(extended_end_s))
    extended = summarize_capture(extended_capture)
    temporal, richness = experimental_settings()
    source_paths = ("benchmarks/m6_dual_comparison.py", "benchmarks/m6_integrated_simulation.py",
                    "vde/state_estimator.py", "vde/excitation_richness.py", "vde/parameter_rls.py",
                    "benchmarks/m6_demo.py", "benchmarks/m5_replay_adapter.py", "benchmarks/m5_m10_replay.py")
    return dict(schema_version="M6_5C_CF_STEP_OFFLINE_DIAGNOSIS_V1", label="OFFLINE_SIMULATION_DIAGNOSTICS_NOT_EV",
                source_sha256={p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in source_paths},
                ordering="causal baseline + actual mask -> verify 5B -> offline reference scoring/substitutions -> independent extended causal run",
                reproduction=reproduction, settings=synthetic_settings("straight").as_dict(),
                rls_config=asdict(rls_settings()), m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                step=dict(t=STEP_T, cf_before=80000., cf_after=CF_AFTER, cr=95000., mass=1650.),
                baseline=baseline, frozen_nominal=frozen_reference, diagnostic_variants=variants,
                suspect_inputs=suspect_measurements(capture),
                extended_scenario=dict(description="Original pre-step and through t=11 unchanged; continue 0.04*sin^2(2*pi*(t-5)) steering through fixed end, 15 m/s",
                                       end_s=extended_end_s, result=extended))


def plot_trajectories(result, output):
    """Optional standalone scientific figure; plotting never changes results."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(2, 2, figsize=(14, 9), sharex="col")
    rows = result["baseline"]["trace"]
    t = [r["t"] for r in rows]
    labels = {"baseline_replay": "Baseline RLS", "reference_vy_only": "Only reference vy",
              "reference_r_only": "Only reference r", "reference_yaw_interval_only": "Only reference interval yaw target",
              "reference_yaw_endpoint_only": "Only reference endpoint yaw target",
              "combined_reference_vy_r_endpoint": "Combined vy + r + endpoint"}
    colors = ("#161616", "#0072b2", "#e69f00", "#cc79a7", "#56b4e9", "#009e73")
    for j, ratio in enumerate(("Cf/m", "Cr/m")):
        ax = axes[j, 0]
        for (name, variant), color in zip(result["diagnostic_variants"].items(), colors):
            ax.plot(t, [r["theta"][j] for r in variant["trajectory"]], label=labels[name], color=color,
                    linewidth=1.3, alpha=.85)
        ax.plot(t, [r["theta"][j] for r in result["frozen_nominal"]["trajectory"]],
                label="Frozen nominal", color="#999999", linestyle=":", linewidth=2)
        ax.plot(t, [r["reference_scoring_only"]["ratios"][j] for r in rows],
                label="Planted ratio", color="#d55e00", linestyle="--", linewidth=1.6)
        ax.set_ylabel(ratio+" [N/(rad kg)]")
        ax.set_xlim(5., 15.)
        ax.set_title("Original 5B trajectory: fixed accepted observations")
        extended = result["extended_scenario"]["result"]["trace"]
        ax = axes[j, 1]
        tx = [r["t"] for r in extended]
        planted = np.array([r["reference_scoring_only"]["ratios"][j] for r in extended])
        ax.fill_between(tx, .9*planted, 1.1*planted, color="#009e73", alpha=.12, label="10% band")
        ax.plot(tx, [r["rls"]["theta"][j] for r in extended], color="#161616", label="Extended causal RLS")
        ax.plot(tx, planted, color="#d55e00", linestyle="--", label="Planted ratio")
        ax.axvline(result["extended_scenario"]["result"]["reached_10s_gate_open_at"] or tx[-1],
                   color="#0072b2", linestyle=":", label="10 s gate exposure")
        ax.set_xlim(5., tx[-1])
        ax.set_title("Continued excitation: authorization recomputed causally")
    for ax in axes.flat:
        ax.axvline(STEP_T, color="#777777", linewidth=.8)
        ax.grid(alpha=.2)
    axes[1, 0].set_xlabel("Scenario time [s]")
    axes[1, 1].set_xlabel("Scenario time [s]")
    axes[0, 0].legend(fontsize=7, ncol=2)
    axes[0, 1].legend(fontsize=8)
    fig.tight_layout()
    Path(output).parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--prior-5b", default=PRIOR_5B, type=Path)
    parser.add_argument("--extended-end-s", type=float, default=24.)
    parser.add_argument("--plot-output", type=Path)
    args = parser.parse_args()
    result = run_diagnosis(args.prior_5b, args.extended_end_s)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False)+"\n", encoding="utf-8")
    if args.plot_output:
        plot_trajectories(result, args.plot_output)
    print(json.dumps(dict(output=str(args.output.resolve()), reproduction=result["reproduction"],
                         baseline=result["baseline"]["scores"],
                         extended={k:v for k,v in result["extended_scenario"]["result"].items() if k != "trace" and k != "accepted_observation_identities"})))


if __name__ == "__main__":
    main()
