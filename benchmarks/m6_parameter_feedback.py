"""5D opt-in simulation of accepted M6 ratios in the NEXT M3 prediction.

python -m benchmarks.m6_parameter_feedback --output .internal-reports/2026-11-12-m6-milestone-5d-parameter-feedback.json

No runtime module or default pipeline changes. References are opaque sidecars
during both causal branches, then used only in the scorer. No fixed gate mask.
"""

import argparse
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
import platform

import numpy as np

from .m3_end_to_end import synthetic_settings
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayRunner
from .m6_cf_step_diagnosis import extended_sensor_stream, stats
from .m6_demo import rls_settings
from .m6_dual_comparison import STEP_T, sensor_stream, tracking_event
from .m6_integrated_simulation import (
    DT, GYRO_BIAS, CorrectedYawDerivative, aligned_observation, calibrated_ay,
)
from vde.parameter_rls import CorneringRLS


PRIOR_5C = Path(".internal-reports/2026-11-12-m6-milestone-5c-cf-step-diagnosis.json")


class ParameterFeedbackRunner:
    """Simulation-only composition; fixed nominal prediction is the default.

    A session/sensor/M3 identity change clears held AND pending ratios before
    the original pipeline handles its existing reset protocol. A new RLS and
    derivative accompany that reset. Within an identity, only accepted M6
    results stage feedback. Skips/rejections never replace held/pending values.

    M3.nominal is an immutable parameter record replaced at a frame boundary
    on this benchmark instance only. The original M3.update then uses that
    single record for state prediction, its Jacobian, observability and envelope
    checks. No callback can change it midway through the original update.
    """

    def __init__(self, *, enable_parameter_feedback=False):
        self.enabled = enable_parameter_feedback
        self.settings = synthetic_settings("straight")
        self.runner = M5ReplayRunner(self.settings, *experimental_settings(), allow_test_ay_correction=True)
        self._identity = None
        self._reset_parameters()

    def _reset_parameters(self):
        self.rls = CorneringRLS(self.settings.nominal, rls_settings())
        self.derivative = CorrectedYawDerivative()
        self._held = tuple(self.rls.result().theta)
        self._source = self._pending = None

    def step(self, sample):
        """Accept sensors only; no reference/scoring argument exists."""
        raw = sample.raw
        identity = (raw.frame_id.session_id, raw.frame_id.sensor_epoch, sample.m3_epoch)
        identity_reset = identity != self._identity
        if identity_reset:
            self._reset_parameters()
            self.runner.adapter.reset()
            self._identity = identity
        new_feedback = False
        if self.enabled and self._pending is not None:
            source, theta = self._pending
            if source["frame_id"]["cycle_id"] >= raw.frame_id.cycle_id:
                raise ValueError("feedback source must precede prediction endpoint cycle")
            self._source, self._held = source, theta
            self._pending = None
            new_feedback = True
        p = self.settings.nominal
        model = (replace(p, cf_n_per_rad=self._held[0]*p.mass_kg, cr_n_per_rad=self._held[1]*p.mass_kg)
                 if self.enabled and self._source is not None else p)
        # New M3 instances created during pipeline.step use settings.nominal.
        # There can be no accepted M6 feedback before that M3 exists, or across
        # an identity reset. Thus their first snapshot is necessarily nominal.
        if self.runner.pipeline.m3 is not None and not identity_reset:
            self.runner.pipeline.m3.nominal = model
        outcome = self.runner.step(sample, corrected_ay=calibrated_ay(sample))
        mapped, pipeline = outcome.m5, outcome.pipeline
        target = self.derivative.update(mapped.frame, mapped.yaw_mode)
        observation, alignment = aligned_observation(mapped, target)
        before = self.rls.result()
        result = self.rls.update(mapped, observation)
        estimate = pipeline.estimate
        actual_model = self.runner.pipeline.m3.nominal if estimate is not None else None
        used_ratios = ((actual_model.cf_n_per_rad/actual_model.mass_kg,
                        actual_model.cr_n_per_rad/actual_model.mass_kg) if actual_model else None)
        used_source = self._source
        if self.enabled and result.updated:
            self._pending = (dict(frame_id=asdict(raw.frame_id), m3_epoch=sample.m3_epoch, t=raw.t), result.theta)
        return dict(t=raw.t, frame_id=asdict(raw.frame_id), m3_epoch=sample.m3_epoch,
                    reset=pipeline.reset, parameter_identity_reset=identity_reset,
                    parameter_feedback=dict(enabled=self.enabled, ratios_used_by_m3=used_ratios,
                        accepted_ratio_snapshot=self._held, source=used_source,
                        source_cycle=used_source["frame_id"]["cycle_id"] if used_source else None,
                        new_feedback_applied=new_feedback, m3_update_ran=estimate is not None,
                        model=asdict(actual_model) if actual_model else None,
                        staged_for_next_prediction=(dict(source=self._pending[0], theta=self._pending[1])
                                                    if self._pending else None)),
                    m2_yaw=asdict(pipeline.correction.r), m2_feedback_decision=asdict(pipeline.decision) if pipeline.decision else None,
                    m3=asdict(estimate) if estimate else None, gate=asdict(mapped.decision),
                    vy=asdict(mapped.vy) if mapped.vy else None,
                    yaw_derivative=asdict(target), alignment_reason=alignment,
                    observation=asdict(observation) if observation else None,
                    rls=asdict(result), freeze_on_skip=(result.updated or
                        (before.theta == result.theta and before.covariance == result.covariance)))


def capture_pair(stream):
    """Same sensor objects, independent causal states and no reference reads."""
    runners = dict(control=ParameterFeedbackRunner(), candidate=ParameterFeedbackRunner(enable_parameter_feedback=True))
    traces = {name: [] for name in runners}
    references = []
    digest = hashlib.sha256()
    for phase, sample, opaque_reference in stream:
        digest.update(json.dumps(asdict(sample), sort_keys=True).encode())
        for name, runner in runners.items():
            row = runner.step(sample)
            row["phase"] = phase
            traces[name].append(row)
        references.append(opaque_reference)
    return dict(traces=traces, references=references, sensor_sha256=digest.hexdigest())


def selected_rows(rows, start, end, end_inclusive=True):
    return [r for r in rows if r["t"] >= start and (r["t"] <= end if end_inclusive else r["t"] < end)]


def accepted_id(row):
    obs = row["observation"]
    return dict(frame_id=row["frame_id"], m3_epoch=row["m3_epoch"], t=row["t"],
                source_times=obs["source_times"], yaw_target_source_t=obs["yaw_accel"]["source_t"],
                derivative_support=row["yaw_derivative"]["support"])


def coverage(rows):
    return dict(frames=len(rows), m3_present=sum(r["m3"] is not None for r in rows),
        lateral_valid=sum(bool(r["m3"] and r["m3"]["lateral_valid"]) for r in rows),
        yaw_bias_valid=sum(bool(r["m3"] and r["m3"]["yaw_bias_valid"]) for r in rows),
        yaw_updates=sum(bool(r["m3"] and r["m3"]["yaw_update_used"]) for r in rows),
        m3_health=dict(Counter(r["m3"]["health"] if r["m3"] else "unavailable" for r in rows)),
        m3_reasons=dict(Counter(r["m3"]["reason"] if r["m3"] else "unavailable" for r in rows)),
        gate_open_frames=sum(r["gate"]["gate_open"] for r in rows),
        gate_open_exposure_s=DT*sum(r["gate"]["gate_open"] for r in rows),
        gate_reasons=dict(Counter(r["gate"]["reason"] for r in rows)),
        m6_accepted_updates=sum(r["rls"]["updated"] for r in rows),
        m6_reasons=dict(Counter(r["rls"]["reason"] for r in rows)),
        yaw_modes=dict(Counter(r["m2_yaw"]["mode"] for r in rows)),
        new_parameter_feedback_applications=sum(r["parameter_feedback"]["new_feedback_applied"] for r in rows),
        freeze_on_every_skip=all(r["freeze_on_skip"] for r in rows))


def error_scores(rows, references):
    """All ratios scored on every time tick; state availability stays explicit."""
    ratio_error = np.array([np.array(r["rls"]["theta"])-references[r["t"]]["ratios"] for r in rows])
    relative = np.array([100*e/references[r["t"]]["ratios"] for r, e in zip(rows, ratio_error)])
    states = [r for r in rows if r["m3"] is not None]
    valid = [r for r in states if r["m3"]["lateral_valid"]]
    bias_valid = [r for r in states if r["m3"]["yaw_bias_valid"]]
    corrected = [r for r in rows if r["m2_yaw"]["estimate_approved"] and r["m2_yaw"]["correction_applied"]]
    derivatives = [r for r in rows if r["yaw_derivative"]["signal"]]
    return dict(frames=len(rows), ratio_rmse=np.sqrt(np.mean(ratio_error**2, axis=0)).tolist(),
        ratio_signed_error_mean=ratio_error.mean(axis=0).tolist(),
        ratio_signed_relative_error_mean_pct=relative.mean(axis=0).tolist(),
        ratio_signed_relative_error_min_pct=relative.min(axis=0).tolist(),
        ratio_signed_relative_error_max_pct=relative.max(axis=0).tolist(),
        final_theta=rows[-1]["rls"]["theta"], final_signed_error=ratio_error[-1].tolist(),
        final_signed_relative_error_pct=relative[-1].tolist(),
        final_absolute_relative_error_pct=np.abs(relative[-1]).tolist(),
        vy_error_valid_mps=stats([r["m3"]["vy_mps"]-references[r["t"]]["vy"] for r in valid]),
        m3_internal_vy_error_all_present_mps=stats([r["m3"]["state"][0]-references[r["t"]]["vy"] for r in states]),
        m3_internal_r_error_all_present_radps=stats([r["m3"]["state"][1]-references[r["t"]]["r"] for r in states]),
        m3_bias_error_valid_radps=stats([r["m3"]["total_yaw_bias_radps"]-GYRO_BIAS for r in bias_valid]),
        m3_internal_bias_error_all_present_radps=stats([r["m3"]["state"][2]-GYRO_BIAS for r in states]),
        corrected_yaw_error_approved_radps=stats([r["m2_yaw"]["corrected_value"]-
            references[r["m2_yaw"]["raw"]["source_t"]]["r"] for r in corrected]),
        applied_yaw_offset_radps=stats([r["m2_yaw"]["applied_offset"] for r in corrected]),
        applied_yaw_offset_error_radps=stats([r["m2_yaw"]["applied_offset"]-GYRO_BIAS for r in corrected]),
        applied_offset_slew_radps2=stats([r["yaw_derivative"]["offset_slew_radps2"] for r in derivatives]),
        m3_nis=stats([r["m3"]["nis"] for r in states if r["m3"]["nis"] is not None]))


def score_pair(capture, case):
    traces = capture["traces"]
    reference_by_time = {r["t"]: ref for r, ref in zip(traces["control"], capture["references"])}
    end = traces["control"][-1]["t"]
    windows = (dict(active=(5., 11., False), return_straight=(11., end, True)) if case == "clean_5a"
               else dict(pre_step_maneuver=(5., STEP_T, False), post_step=(STEP_T, end, True), terminal=(end-1., end, True)))
    branches = {}
    for name, rows in traces.items():
        exposures = 0
        for row in rows:
            # Attach scoring truth ONLY after BOTH causal traces are complete.
            row["reference_scoring_only"] = reference_by_time[row["t"]]
            if row["t"] >= STEP_T:
                exposures += int(row["gate"]["gate_open"])
            row["post_step_gate_open_s"] = exposures*DT
        accepted = [accepted_id(r) for r in rows if r["rls"]["updated"]]
        branches[name] = dict(coverage=coverage(rows), windows={}, accepted_observation_identities=accepted,
            accepted_mask_sha256=hashlib.sha256(json.dumps(accepted, sort_keys=True).encode()).hexdigest(),
            first_update_t=next((r["t"] for r in rows if r["rls"]["updated"]), None),
            last_update_t=next((r["t"] for r in reversed(rows) if r["rls"]["updated"]), None),
            final_rls=rows[-1]["rls"],
            tracking_10pct=tracking_event(rows, "rls", .1),
            tracking_origin_t=STEP_T,
            tracking_origin_note="actual Cf event" if case != "clean_5a" else "same t=8 scoring origin; no event in clean case",
            trace=rows)
        first_update = branches[name]["first_update_t"]
        rejection = next((r for r in rows if r["m3"] and r["m3"]["reason"] == "yaw_innovation_rejected"), None)
        branches[name]["first_yaw_rejection"] = (dict(t=rejection["t"], nis=rejection["m3"]["nis"],
            innovation=rejection["m3"]["innovation"], innovation_variance=rejection["m3"]["innovation_variance"],
            model_feedback=rejection["parameter_feedback"], state=rejection["m3"]["state"],
            corrected_yaw=rejection["m2_yaw"]["corrected_value"], gate_reason=rejection["gate"]["reason"])
            if rejection else None)
        branches[name]["first_lateral_invalid_after_first_update_t"] = next((r["t"] for r in rows
            if first_update is not None and r["t"] > first_update and r["m3"] and not r["m3"]["lateral_valid"]), None)
        branches[name]["first_yaw_correction_unavailable_after_first_update_t"] = next((r["t"] for r in rows
            if first_update is not None and r["t"] > first_update and not r["m2_yaw"]["estimate_approved"]), None)
        before_step = next(r for r in reversed(rows) if r["t"] < STEP_T)
        branches[name]["before_t8_rls"] = before_step["rls"]
        branches[name]["cr_change_from_before_t8"] = rows[-1]["rls"]["theta"][1]-before_step["rls"]["theta"][1]
        for window, (start, stop, inclusive) in windows.items():
            selected = selected_rows(rows, start, stop, inclusive)
            branches[name]["windows"][window] = dict(interval=dict(start_t=start, end_t=stop, end_inclusive=inclusive),
                coverage=coverage(selected), errors=error_scores(selected, reference_by_time))
    matched = {}
    for window, (start, stop, inclusive) in windows.items():
        pairs = [(a, b) for a, b in zip(traces["control"], traces["candidate"])
                 if a["t"] >= start and (a["t"] <= stop if inclusive else a["t"] < stop)]
        common_valid = [(a, b) for a, b in pairs if a["m3"] and b["m3"]
                        and a["m3"]["lateral_valid"] and b["m3"]["lateral_valid"]]
        common_yaw = [(a, b) for a, b in pairs if all(r["m2_yaw"]["estimate_approved"]
                       and r["m2_yaw"]["correction_applied"] for r in (a, b))]
        masks = [{r["frame_id"]["cycle_id"] for r in selected_rows(traces[n], start, stop, inclusive) if r["rls"]["updated"]}
                 for n in ("control", "candidate")]
        matched[window] = dict(time_frames=len(pairs), common_lateral_valid_frames=len(common_valid),
            common_valid_vy_error_mps={name: stats([pair[i]["m3"]["vy_mps"]-reference_by_time[pair[i]["t"]]["vy"]
                                                   for pair in common_valid]) for i, name in enumerate(traces)},
            common_approved_yaw_frames=len(common_yaw),
            common_approved_yaw_error_radps={name: stats([pair[i]["m2_yaw"]["corrected_value"]-
                reference_by_time[pair[i]["m2_yaw"]["raw"]["source_t"]]["r"] for pair in common_yaw])
                for i, name in enumerate(traces)},
            updates_both=len(masks[0] & masks[1]), updates_control_only=len(masks[0]-masks[1]),
            updates_candidate_only=len(masks[1]-masks[0]))
    return dict(case=case, sensor_sha256=capture["sensor_sha256"], total_frames=len(traces["control"]),
        branches=branches, matched_comparisons=matched,
        scoring_convention="ratio errors on identical time intervals including held estimates; valid-state branch masks and common-valid masks reported separately; unqualified internal states are diagnostic only",
        persistence_rule="5C: both absolute relative ratio errors <=10% continuously for 1.0 s scenario wall span, with >=1 post-step update",
        exposure_convention="0.01 s per open tick; independent branch gates; not elapsed wall span or accepted-update count")


def verify_prior_control(result, prior_path):
    raw = Path(prior_path).read_bytes()
    prior = json.loads(raw)
    old = prior["extended_scenario"]["result"]["trace"]
    new = result["branches"]["control"]["trace"]
    if len(old) != len(new):
        raise ValueError("5C extended control frame count differs")
    for a, b in zip(old, new):
        if (a["t"] != b["t"] or a["rls"] != json.loads(json.dumps(b["rls"]))
                or a["gate_decision"] != json.loads(json.dumps(b["gate"]))
                or a["r_corr"]["signal"]["value"] != b["m2_yaw"]["corrected_value"]
                or a["vy"] != json.loads(json.dumps(b["vy"]))):
            raise ValueError("5C extended control discrepancy at t="+str(a["t"]))
    return dict(source=str(prior_path), source_sha256=hashlib.sha256(raw).hexdigest(),
                exact_control_rls_full_gate_vy_and_corrected_yaw=True, frames=len(new))


def run_experiment(prior_path=PRIOR_5C):
    scenarios = []
    for case, stream in (("clean_5a", sensor_stream("clean_5a")),
                         ("extended_cf_step", extended_sensor_stream())):
        capture = capture_pair(stream)
        scenarios.append(score_pair(capture, case))
    reproduction = verify_prior_control(scenarios[1], prior_path)
    temporal, richness = experimental_settings()
    source_paths = ("vde/state_estimator.py", "vde/parameter_rls.py", "benchmarks/m3_pipeline.py",
                    "benchmarks/m5_replay_adapter.py", "benchmarks/m6_integrated_simulation.py",
                    "benchmarks/m6_cf_step_diagnosis.py", "benchmarks/m6_parameter_feedback.py")
    return dict(schema_version="M6_5D_DELAYED_PARAMETER_FEEDBACK_V1", label="OPT_IN_SIMULATION_NOT_EV",
        settings=synthetic_settings("straight").as_dict(), rls_config=asdict(rls_settings()),
        m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
        feedback_contract="accepted cycle k ratios can first affect M3 prediction k->k+1; hold on skip/reject; reset to nominal per session/sensor/M3 epoch",
        reproduction_5c=reproduction, python=platform.python_version(), numpy=np.__version__,
        source_sha256={p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in source_paths}, scenarios=scenarios)


def plot_experiment(result, output):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    fig, axes = plt.subplots(3, 2, figsize=(14, 10), sharex="col")
    for col, scenario in enumerate(result["scenarios"]):
        for name, color in (("control", "#0072b2"), ("candidate", "#d55e00")):
            trace = scenario["branches"][name]["trace"]
            t = [r["t"] for r in trace]
            for j in (0, 1):
                axes[j, col].plot(t, [r["rls"]["theta"][j] for r in trace], color=color, label=name)
            axes[2, col].plot(t, [r["m3"]["state"][0]-r["reference_scoring_only"]["vy"] if r["m3"] else np.nan
                                  for r in trace], color=color, label=name)
        for j in (0, 1):
            truth = np.array([r["reference_scoring_only"]["ratios"][j] for r in trace])
            axes[j, col].plot(t, truth, color="#222222", linestyle="--", label="planted")
            axes[j, col].fill_between(t, .9*truth, 1.1*truth, color="#009e73", alpha=.10)
        axes[0, col].set_title(scenario["case"])
        axes[0, col].legend()
        axes[2, col].axhline(0., color="#222222", linewidth=.8)
        axes[2, col].set_xlabel("Scenario time [s]")
        for ax in axes[:, col]:
            ax.set_xlim(5., t[-1])
            ax.grid(alpha=.2)
            if col:
                ax.axvline(STEP_T, color="#777777", linewidth=.8)
    axes[0, 0].set_ylabel("Cf/m [N/(rad kg)]")
    axes[1, 0].set_ylabel("Cr/m [N/(rad kg)]")
    axes[2, 0].set_ylabel("Internal M3 vy error [m/s]\n(includes unqualified states)")
    fig.tight_layout()
    fig.savefig(output, dpi=160)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--prior-5c", type=Path, default=PRIOR_5C)
    parser.add_argument("--plot-output", type=Path)
    args = parser.parse_args()
    result = run_experiment(args.prior_5c)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, sort_keys=True, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    if args.plot_output:
        args.plot_output.parent.mkdir(parents=True, exist_ok=True)
        plot_experiment(result, args.plot_output)
    print(json.dumps({s["case"]: {n: dict(coverage=b["coverage"], final=b["final_rls"]["theta"], tracking_10pct=b["tracking_10pct"])
                                 for n, b in s["branches"].items()} for s in result["scenarios"]}))


if __name__ == "__main__":
    main()
