"""5E offline snapshots and a 2x2 one-step diagnosis; no runtime changes.

python -m benchmarks.m6_first_yaw_rejection --output <fresh-diagnostics.json>
"""

import argparse
from copy import deepcopy
from dataclasses import asdict, dataclass, replace
import hashlib
import json
from pathlib import Path
import platform
import subprocess

import numpy as np

from .m6_dual_comparison import sensor_stream
from .m6_parameter_feedback import ParameterFeedbackRunner, run_experiment
from vde.state_estimator import EKFInput, VehicleStateEKF, bicycle_step


PRIOR_5D = Path(".internal-reports/2026-11-12-m6-milestone-5d-parameter-feedback.json")
CHECKPOINT = "6afccff08bb9d8bf77eb4c603e3c54a68aea05c3"


def canonical_hash(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"),
                                     allow_nan=False).encode()).hexdigest()


def detached_filter(model):
    """Copy filter data, excluding any observational instance-method wrapper."""
    clone = VehicleStateEKF.__new__(VehicleStateEKF)
    clone.__dict__ = deepcopy({k: v for k, v in vars(model).items() if k != "update"})
    return clone


@dataclass(frozen=True)
class Snapshot:
    before: VehicleStateEKF
    sample: EKFInput

    def payload(self):
        m = self.before
        return dict(state=m._x.tolist(), covariance=m._p.tolist(), state_t=m._t,
                    cycle=m._cycle, held_controls=m._previous_control,
                    control_observation_cache=deepcopy(m._controls),
                    selected_model=asdict(m.nominal), config=asdict(m.config),
                    assumptions=asdict(m.assumptions), last_yaw_source=m._last_yaw_source,
                    information_t=m._information_t, first_information_t=m._first_info,
                    accepted_yaw_updates=m._updates, numerical_failure=m._failed,
                    ekf_input=asdict(self.sample))


def observed_step(runner, sample):
    """Observe this runner only, immediately before its unchanged M3 update."""
    model = runner.runner.pipeline.m3
    if model is None:
        return runner.step(sample), None
    snapshots = []
    original = model.update

    def observe(inp):
        snapshots.append(Snapshot(detached_filter(model), deepcopy(inp)))
        return original(inp)

    model.update = observe
    try:
        row = runner.step(sample)
    finally:
        # Restore class dispatch; never patch the runtime class or other runner.
        del model.update
    if len(snapshots) != 1:
        raise ValueError("expected exactly one M3 call on an established filter")
    return row, snapshots[0]


def one_step(snapshot, nominal):
    """Change only Cf/Cr on detached copies; keep this snapshot's observation.

    The explicit calculation uses the original RK4/Jacobian and Q*dt order.
    A second detached copy runs the complete unchanged EKF, including its
    protocol/domain/NIS/validity checks, to verify eligibility and the decision.
    """
    before = snapshot.before
    fixed = ("mass_kg", "inertia_kgm2", "lf_m", "lr_m", "steering_ratio")
    if any(getattr(before.nominal, k) != getattr(nominal, k) for k in fixed):
        raise ValueError("one-step intervention may change only model stiffnesses")
    frame = snapshot.sample.bias_input.measurements
    dt = frame.t - before._t
    if before._previous_control is None or dt <= 0:
        raise ValueError("diagnosis requires a held control and forward prediction")
    state, phi = bicycle_step(before._x.copy(), *before._previous_control, dt, nominal)
    covariance = phi @ before._p @ phi.T
    covariance += np.diag(before.config.process_spectral_density) * dt
    h = np.array([0., 1., 1.])
    predicted_raw = float(state[1] + state[2])
    predicted_corrected = predicted_raw - frame.r.applied_offset
    innovation = float(frame.r.corrected_value - predicted_corrected)
    variance = float(h @ covariance @ h + before.config.yaw_variance)
    nis = innovation**2 / variance
    runtime = detached_filter(before)
    runtime.nominal = nominal
    outcome = runtime.update(deepcopy(snapshot.sample))
    if outcome.nis is None:
        raise ValueError("counterfactual has no eligible yaw test: " + outcome.reason)
    np.testing.assert_allclose([innovation, variance, nis],
                               [outcome.innovation, outcome.innovation_variance, outcome.nis],
                               rtol=0, atol=1e-14)
    accepted = nis <= before.config.innovation_nis_limit
    if outcome.yaw_update_used != accepted:
        raise ValueError("offline and unchanged runtime yaw decisions differ")
    return dict(model=asdict(nominal), ratios=[nominal.cf_n_per_rad/nominal.mass_kg,
                                             nominal.cr_n_per_rad/nominal.mass_kg],
                predicted_state=state.tolist(), predicted_covariance=covariance.tolist(),
                discrete_jacobian=phi.tolist(), dt=dt,
                predicted_yaw_radps=float(state[1]), predicted_total_yaw_bias_radps=float(state[2]),
                predicted_raw_gyro_radps=predicted_raw,
                predicted_corrected_gyro_radps=predicted_corrected,
                raw_gyro_radps=frame.r.raw.value, corrected_gyro_radps=frame.r.corrected_value,
                applied_offset_radps=frame.r.applied_offset,
                raw_equivalent_innovation=frame.r.raw.value-predicted_raw,
                innovation=innovation, innovation_variance=variance, nis=nis,
                nis_limit=before.config.innovation_nis_limit,
                yaw_decision="accept" if accepted else "reject",
                runtime_result=asdict(outcome))


def capture_clean(stream=None):
    """Sensor-only causal replay. Reference sidecars are never inspected."""
    runners = dict(control=ParameterFeedbackRunner(),
                   candidate=ParameterFeedbackRunner(enable_parameter_feedback=True))
    traces = {name: [] for name in runners}
    snapshots = {name: {} for name in runners}
    history = {name: [] for name in runners}
    digest = hashlib.sha256()
    for _, sample, _opaque in (sensor_stream("clean_5a") if stream is None else stream):
        digest.update(json.dumps(asdict(sample), sort_keys=True).encode())
        for name, runner in runners.items():
            row, snap = observed_step(runner, sample)
            traces[name].append(row)
            cycle = sample.raw.frame_id.cycle_id
            if snap is not None and cycle <= 550:
                probe = one_step(snap, snap.before.nominal) if cycle >= 500 else None
                history[name].append(dict(cycle=cycle, t=row["t"],
                    model=row["parameter_feedback"]["model"],
                    source_cycle=row["parameter_feedback"]["source_cycle"],
                    pre_state=snap.before._x.tolist(), pre_covariance=snap.before._p.tolist(),
                    predicted_state=probe["predicted_state"] if probe else None,
                    predicted_covariance=probe["predicted_covariance"] if probe else None,
                    innovation=row["m3"]["innovation"], nis=row["m3"]["nis"],
                    posterior_state=row["m3"]["state"],
                    applied_offset=row["m2_yaw"]["applied_offset"],
                    accepted_m6_ratios=row["rls"]["theta"], m6_updated=row["rls"]["updated"]))
                if cycle in (544, 545):
                    snapshots[name][cycle] = snap
    return dict(traces=traces, snapshots=snapshots, history=history, sensor_sha256=digest.hexdigest())


def first_divergences(capture):
    histories = [{r["cycle"]: r for r in capture["history"][n]} for n in ("control", "candidate")]
    keys = ("model", "pre_state", "pre_covariance", "predicted_state", "predicted_covariance",
            "innovation", "nis", "posterior_state", "applied_offset", "accepted_m6_ratios")
    result = {}
    for key in keys:
        for cycle in sorted(histories[0].keys() & histories[1].keys()):
            a, b = (h[cycle] for h in histories)
            if a[key] != b[key]:
                result[key] = dict(cycle=cycle, t=a["t"], control=a[key], candidate=b[key])
                break
        else:
            result[key] = None
    # Components matter: total bias is constant during prediction but its
    # posterior can start moving as soon as the changed dynamics are updated.
    for label, state_key, component in (("predicted_yaw", "predicted_state", 1),
                                         ("predicted_bias", "predicted_state", 2),
                                         ("posterior_bias", "posterior_state", 2)):
        result[label] = next((dict(cycle=k, t=histories[0][k]["t"],
                                  control=histories[0][k][state_key][component],
                                  candidate=histories[1][k][state_key][component])
                             for k in sorted(histories[0].keys() & histories[1].keys())
                             if histories[0][k][state_key] is not None
                             and histories[0][k][state_key][component] != histories[1][k][state_key][component]), None)
    return result


def four_cases(capture):
    nominal = ParameterFeedbackRunner().settings.nominal
    source = capture["traces"]["candidate"][544]
    if not source["rls"]["updated"]:
        raise ValueError("cycle 544 must be an accepted ratio source")
    cf, cr = source["rls"]["theta"]
    accepted = replace(nominal, cf_n_per_rad=cf*nominal.mass_kg, cr_n_per_rad=cr*nominal.mass_kg)
    cases = {}
    for branch in ("control", "candidate"):
        for label, model in (("nominal", nominal), ("cycle544_ratios", accepted)):
            result = one_step(capture["snapshots"][branch][545], model)
            diagonal = (branch == "control") == (label == "nominal")
            result.update(snapshot_branch=branch, model_label=label, diagonal=diagonal)
            if diagonal:
                recorded = capture["traces"][branch][545]["m3"]
                if canonical_hash(result["runtime_result"]) != canonical_hash(recorded):
                    raise ValueError("diagonal failed to reproduce entire recorded M3 result")
            cases[branch+"__"+label] = result
    return cases


def verify_saved_5d(path=PRIOR_5D):
    """Reproduce both original scenarios before evaluating counterfactuals."""
    raw = Path(path).read_bytes()
    saved = json.loads(raw)
    current = run_experiment()
    expected, actual = canonical_hash(saved), canonical_hash(current)
    if expected != actual:
        raise ValueError("5D baseline discrepancy; stop before counterfactuals")
    return dict(source=str(path), source_sha256=hashlib.sha256(raw).hexdigest(),
                complete_canonical_match=True, canonical_sha256=actual,
                scenarios=[dict(case=s["case"], sensor_sha256=s["sensor_sha256"],
                    branches={n: dict(coverage=b["coverage"], last_update_t=b["last_update_t"],
                                      first_yaw_rejection=b["first_yaw_rejection"])
                              for n, b in s["branches"].items()}) for s in current["scenarios"]])


def diagnose(prior=PRIOR_5D):
    reproduction = verify_saved_5d(prior)
    capture = capture_clean()
    checkpoint_files = subprocess.check_output(
        ["git", "diff-tree", "--no-commit-id", "--name-only", "-r", CHECKPOINT], text=True).splitlines()
    lifecycle = {}
    for name, rows in capture["traces"].items():
        selected = [r for r in rows if 519 <= r["frame_id"]["cycle_id"] <= 555]
        lifecycle[name] = [dict(cycle=r["frame_id"]["cycle_id"], t=r["t"],
            m6_updated=r["rls"]["updated"], m6_updates=r["rls"]["update_count"],
            model_feedback=r["parameter_feedback"], gate_reason=r["gate"]["reason"],
            yaw_mode=r["m2_yaw"]["mode"], yaw_expiry=r["m2_yaw"]["expiry_reason"],
            m3_health=r["m3"]["health"], lateral_valid=r["m3"]["lateral_valid"],
            bias_valid=r["m3"]["yaw_bias_valid"], feedback_action=r["m3"]["feedback"]["r"]["action"],
            innovation=r["m3"]["innovation"], nis=r["m3"]["nis"]) for r in selected]
    sources = checkpoint_files + ["vde/state_estimator.py", "vde/bias_feedback.py",
                                  "benchmarks/m3_pipeline.py", "benchmarks/m6_first_yaw_rejection.py",
                                  "tests/test_m6_first_yaw_rejection.py"]
    return dict(schema_version="M6_5E_FIRST_YAW_REJECTION_V1", checkpoint_sha=CHECKPOINT,
        checkpoint_files=checkpoint_files, baseline_reproduction=reproduction,
        python=platform.python_version(), numpy=np.__version__,
        source_sha256={p: hashlib.sha256(Path(p).read_bytes()).hexdigest() for p in sources},
        clean_sensor_sha256=capture["sensor_sha256"],
        snapshots={n: {str(k): s.payload() for k, s in frames.items()}
                   for n, frames in capture["snapshots"].items()},
        first_divergences=first_divergences(capture),
        history_519_545={n: [r for r in rows if 519 <= r["cycle"] <= 545]
                         for n, rows in capture["history"].items()},
        lifecycle_519_555=lifecycle, four_cases=four_cases(capture),
        convention="x=(vy,r,total raw gyro bias); innovation=(raw-offset)-(r_pred+b_pred-offset)",
        intervention="change only Cf/Cr for one prediction and its covariance; preserve branch state, P, held controls, input, Q/R and full runtime checks",
        references="no reference-sidecar reads in capture or one-step diagnostics; no truth substitution")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior-5d", type=Path, default=PRIOR_5D)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = diagnose(args.prior_5d)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2, sort_keys=True, allow_nan=False)+"\n", encoding="utf-8")
    for key, case in result["four_cases"].items():
        print(key, "yaw", case["predicted_yaw_radps"], "bias", case["predicted_total_yaw_bias_radps"],
              "innovation", case["innovation"], "S", case["innovation_variance"],
              "NIS", case["nis"], case["yaw_decision"])
    print("first_divergences", json.dumps(result["first_divergences"], sort_keys=True))


if __name__ == "__main__":
    main()
