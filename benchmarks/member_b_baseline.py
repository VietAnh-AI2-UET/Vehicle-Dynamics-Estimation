"""MB-2 reproducible offline baseline. Run with --help for demo/replay commands.

The demo keeps simulation calibration, deliberate fault probes and M9-A
synthetic components labelled separately. Replay accepts only the MB-1 raw
Member A export contract. No GT/truth file is read by the online pipeline.
"""

import argparse
from collections import Counter
from contextlib import nullcontext
import csv
from dataclasses import asdict, replace
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

from .member_a_adapter import read_ego, read_nominal, simulator_manifest
from .m3_end_to_end import synthetic_settings
from .m3_pipeline import PipelineSettings
from .m5_m10_replay import experimental_settings
from .m5_replay_adapter import M5ReplayRunner
from .m6_demo import rls_settings
from .m6_integrated_simulation import (
    CorrectedYawDerivative, aligned_observation, calibrated_ay, simulated_stream,
)
from vde.bias_removal import Signal
from vde.driver_torque import (
    BALANCE_EQUATION, POSITIVE_DIRECTION, TORQUE_REFERENCE, TORQUE_UNIT,
    DriverTorqueConfig, DriverTorqueEstimator, TorqueDeclaration, TorqueFrame, TorqueInput,
)
from vde.parameter_rls import CorneringRLS
from vde.parameter_selection import ParameterSource, select_parameters


TRACE_COLUMNS = (
    "session_id", "sensor_epoch", "m3_epoch", "cycle_id", "t", "phase",
    "m3_health", "m3_reason", "m3_lateral_valid", "m3_yaw_bias_valid", "state_valid",
    "vy_mps", "yaw_rate_radps", "beta_rad", "yaw_bias_radps",
    "m5_open", "m5_reason", "ay_status", "m6_updated", "m6_reason", "m6_update_count",
    "rls_cf_over_m", "rls_cr_over_m", "selected_cf_over_m", "selected_cr_over_m",
    "selected_kus_rad_per_mps2", "parameter_source", "fallback_active", "selection_reason",
)
FAULT_CYCLE = 1100  # Experimental probe at 11 s, after actual accepted updates.


def _write_json(path, value):
    Path(path).write_text(json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def run_frames(samples, settings, trace_path, *, simulation_calibration=False,
               failure_cycle=None, missing_steering_cycle=None):
    """Process only ego frames and declared configuration, not scoring data.

    Fault injection is a benchmark-only one-tick exception at the real M3
    prediction call. The unchanged filter catches it and latches failure.
    No result/validity flag or parameter value is replaced to fake recovery.
    """
    temporal, richness = experimental_settings()
    runner = M5ReplayRunner(settings, temporal, richness, allow_test_ay_correction=simulation_calibration)
    estimator = CorneringRLS(settings.nominal, rls_settings())
    derivative = CorrectedYawDerivative()
    initial = estimator.result()
    counts, sources, health, reasons = Counter(), Counter(), Counter(), Counter()
    exact_freeze, first_update, event, previous_selection = True, None, None, None
    selection = result = None
    with Path(trace_path).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=TRACE_COLUMNS)
        writer.writeheader()
        for phase, sample in samples:
            cycle = sample.raw.frame_id.cycle_id
            missing = cycle == missing_steering_cycle
            failure = cycle == failure_cycle
            if missing:
                sample = replace(sample, steering_wheel_angle=Signal(None, False, None))
            if failure and runner.pipeline.m3 is None:
                raise ValueError("failure probe requires an initialized M3")
            injection = (patch("vde.state_estimator.bicycle_step", side_effect=FloatingPointError("MB2 probe"))
                         if failure else nullcontext())
            before = estimator.result()
            with injection:
                outcome = runner.step(sample, corrected_ay=calibrated_ay(sample) if simulation_calibration else None)
            mapped, estimate = outcome.m5, outcome.pipeline.estimate
            target = derivative.update(mapped.frame, mapped.yaw_mode)
            observation, _ = aligned_observation(mapped, target)
            result = estimator.update(mapped, observation)
            frozen = (result.theta, result.covariance) == (before.theta, before.covariance)
            exact_freeze &= result.updated or frozen
            selection = select_parameters(settings.nominal, mapped.frame, estimate, result,
                                          gate_open=mapped.decision.gate_open)
            if failure or missing:
                event = dict(cycle=cycle, t=sample.raw.t,
                             kind="forced_m3_numerical_failure" if failure else "missing_steering",
                             previous_source=previous_selection.source.value if previous_selection else None,
                             previous_selected_ratios=previous_selection.ratios if previous_selection else None,
                             prior_update_count=before.update_count,
                             current_m3_health=estimate.health.value if estimate else "unavailable",
                             selection=asdict(selection), rls_state_unchanged=frozen, m6_updated=result.updated)
            counts["cycles"] += 1
            counts["state_valid"] += int(selection.state_valid)
            counts["m3_lateral_valid"] += int(estimate is not None and estimate.lateral_valid)
            counts["gate_open"] += int(mapped.decision.gate_open)
            counts["m6_updates"] += int(result.updated)
            counts["fallback_cycles"] += int(selection.fallback_active)
            sources[selection.source.value] += 1
            health[estimate.health.value if estimate else "unavailable"] += 1
            reasons[mapped.decision.reason.value] += 1
            if result.updated and first_update is None:
                first_update = sample.raw.t
            row = dict(session_id=sample.raw.frame_id.session_id, sensor_epoch=sample.raw.frame_id.sensor_epoch,
                       m3_epoch=sample.m3_epoch, cycle_id=cycle, t=sample.raw.t, phase=phase,
                       m3_health=estimate.health.value if estimate else "unavailable",
                       m3_reason=estimate.reason if estimate else "waiting_for_initialization",
                       m3_lateral_valid=estimate.lateral_valid if estimate else False,
                       m3_yaw_bias_valid=estimate.yaw_bias_valid if estimate else False,
                       state_valid=selection.state_valid,
                       vy_mps=estimate.vy_mps if selection.state_valid else None,
                       yaw_rate_radps=estimate.yaw_rate_radps if selection.state_valid else None,
                       beta_rad=estimate.sideslip_rad if selection.state_valid else None,
                       yaw_bias_radps=estimate.total_yaw_bias_radps if selection.state_valid else None,
                       m5_open=mapped.decision.gate_open, m5_reason=mapped.decision.reason.value,
                       ay_status=mapped.frame.ay_corr.status.value,
                       m6_updated=result.updated, m6_reason=result.reason.value, m6_update_count=result.update_count,
                       rls_cf_over_m=result.theta[0], rls_cr_over_m=result.theta[1],
                       selected_cf_over_m=selection.ratios[0], selected_cr_over_m=selection.ratios[1],
                       selected_kus_rad_per_mps2=selection.kus_rad_per_mps2,
                       parameter_source=selection.source.value, fallback_active=selection.fallback_active,
                       selection_reason=selection.reason)
            writer.writerow({name: ("true" if value else "false") if type(value) is bool else value
                             for name, value in row.items()})
            previous_selection = selection
    if not counts["cycles"]:
        raise ValueError("no input frames")
    if (failure_cycle is not None or missing_steering_cycle is not None) and event is None:
        raise ValueError("requested probe cycle was not reached")
    return dict(counts=dict(counts), parameter_sources=dict(sources), m3_health=dict(health),
                gate_reasons=dict(reasons), exact_freeze_on_every_skip=exact_freeze,
                first_update_t=first_update, nominal_ratios=initial.theta,
                final_adaptive_ratios=result.theta, final_selection=asdict(selection), event=event,
                m5_config=dict(temporal=asdict(temporal), richness=asdict(richness)),
                rls_config=asdict(rls_settings()))


def run_replay(ego, measured, nominal_set, manifest, settings, trace_path):
    """Existing MB-1 contracts stay authoritative; inconsistent files fail."""
    imported = read_nominal(measured, nominal_set, manifest)
    if settings.nominal != imported.parameters:
        raise ValueError("settings nominal parameters differ from the declared nominal-set/measured import")
    if settings.ekf.coordinate_contract != manifest["coordinate_contract"]:
        raise ValueError("settings/manifest coordinate identity mismatch")
    samples = (("member_a_export", sample) for sample in read_ego(ego, manifest, imported))
    result = run_frames(samples, settings, trace_path)
    result["scope"] = "MEMBER_A_RAW_EXPORT_NO_FR_C4_NO_TORQUE_INTEGRATION"
    result["vehicle_id"], result["nominal_set_id"] = imported.vehicle_id, imported.nominal_set_id
    result["input_sha256"] = {key: hashlib.sha256(Path(path).read_bytes()).hexdigest()
                              for key, path in dict(ego=ego, measured=measured, nominal_set=nominal_set).items()}
    return result


def m9_synthetic_demo():
    config = DriverTorqueConfig(.5, .25, 1 / 32, 1 / 64, 1 / 32)
    cases = []
    for name, values in (("AC09", (1., .3, .1)), ("hands_off", (.4, .3, .1)),
                         ("right_torque", (-1., -.3, -.1)), ("missing_aligning", (1., .3, .1)),
                         ("stale_eps", (1., .3, .1)), ("raw_motor_unmapped", (1., .3, .1))):
        clock = "mb2-m9-synthetic/" + name
        inputs = []
        for component, value in zip(("T_sens", "T_EPS", "T_aligning"), values):
            declaration = TorqueDeclaration(TORQUE_UNIT, POSITIVE_DIRECTION, TORQUE_REFERENCE,
                                             BALANCE_EQUATION, clock, "synthetic-fixture/" + component)
            inputs.append(TorqueInput(Signal(value, True, 1.), declaration, 1.))
        frame = TorqueFrame(1., clock, *inputs)
        if name == "missing_aligning":
            frame = replace(frame, T_aligning=None)
        elif name == "stale_eps":
            frame = replace(frame, T_EPS=replace(frame.T_EPS, signal=Signal(.3, True, .5), available_t=.5))
        elif name == "raw_motor_unmapped":
            frame = replace(frame, T_EPS=replace(frame.T_EPS,
                            declaration=replace(frame.T_EPS.declaration, reference_point="motor_shaft")))
        result = DriverTorqueEstimator(config).step(frame)
        cases.append(dict(case=name, result=asdict(result), hands_on=result.hands_on))
    return dict(scope="SYNTHETIC_DECLARED_TORQUE_ONLY_NOT_M9_B", thresholds_experimental=True,
                config=asdict(config), cases=cases)


def _member_a_example(root, base_settings):
    # Generation is a separate plant stage. Online replay below does not read
    # its vehicle-true, disturbance, GT or reference sidecars.
    from script.estimators.nominal.run import NominalSet
    from script.estimators.nominal.writers import write_nominal_set
    from script.sim.config import load_inputs
    from script.sim.run import simulate
    from script.sim.sensors import make_ego
    from script.sim.writers import write_all

    root.mkdir()
    config, vehicle, points = load_inputs(Path("script/sim/configs/straight.yaml"))
    config = replace(config, duration_s=8., scenario=replace(config.scenario, v_end_kmh=36.))
    states, conditions = simulate(config, vehicle, points)
    write_all(root, config, vehicle, states, conditions, make_ego(states, conditions, config, vehicle))
    p = base_settings.nominal
    write_nominal_set(NominalSet(Cf0=p.cf_n_per_rad, Cr0=p.cr_n_per_rad, Iz=p.inertia_kgm2), root / "nominal-set.csv")
    manifest = simulator_manifest(session_id="mb2-member-a-straight", vehicle_id="mb2-demo-vehicle",
                                  nominal_set_id="mb2-declared-experimental-override",
                                  coordinate_contract=base_settings.ekf.coordinate_contract)
    manifest["nominal_override_provenance"] = "existing experimental settings, not identified or truth-fitted"
    imported = read_nominal(root / "vehicle-measured.csv", root / "nominal-set.csv", manifest)
    settings = replace(base_settings, nominal=imported.parameters)
    _write_json(root / "manifest.json", manifest)
    _write_json(root / "settings.json", settings.as_dict())
    return manifest, settings


def run_demo(output):
    settings = synthetic_settings("straight")
    # Discard the scoring sidecar from the existing independent sensor
    # generator. Only its ego samples reach run_frames/filters/selector.
    samples = [(phase, sample) for phase, sample, _scoring in simulated_stream()]
    runs = {}
    runs["integrated"] = run_frames(samples, settings, output / "integrated.csv", simulation_calibration=True)
    runs["forced_failure"] = run_frames(samples, settings, output / "forced-failure.csv",
                                       simulation_calibration=True, failure_cycle=FAULT_CYCLE)
    runs["missing_steering"] = run_frames(samples, settings, output / "missing-steering.csv",
                                         simulation_calibration=True, missing_steering_cycle=FAULT_CYCLE)
    inputs = output / "member-a-inputs"
    manifest, member_a_settings = _member_a_example(inputs, settings)
    runs["member_a_replay"] = run_replay(inputs / "straight-ego.csv", inputs / "vehicle-measured.csv",
                                        inputs / "nominal-set.csv", manifest, member_a_settings,
                                        output / "member-a-replay.csv")
    m9 = m9_synthetic_demo()
    _write_json(output / "m9-synthetic.json", m9)
    checks = dict(
        integrated_updates=runs["integrated"]["counts"]["m6_updates"] > 0,
        healthy_gate_closure_holds_adapted=runs["integrated"]["parameter_sources"].get("adapted_held", 0) > 0,
        exact_freeze_on_skips=all(run["exact_freeze_on_every_skip"] for run in runs.values()),
        raw_replay_gate_closed=runs["member_a_replay"]["counts"]["gate_open"] == 0,
        ac09=m9["cases"][0]["hands_on"] is True and abs(m9["cases"][0]["result"]["driver_torque_nm"] - .6) < 1e-12,
    )
    for name in ("forced_failure", "missing_steering"):
        event = runs[name]["event"]
        checks[name + "_fallback"] = (
            event["prior_update_count"] > 0 and event["previous_source"].startswith("adapted_")
            and event["selection"]["source"] is ParameterSource.NOMINAL_FALLBACK
            and event["selection"]["state_valid"] is False and event["rls_state_unchanged"]
            and not event["m6_updated"]
            and tuple(event["previous_selected_ratios"]) != tuple(runs[name]["nominal_ratios"])
            and tuple(event["selection"]["ratios"]) == tuple(runs[name]["nominal_ratios"])
        )
    if not all(checks.values()):
        raise RuntimeError("baseline checks failed: " + ", ".join(name for name, ok in checks.items() if not ok))
    return dict(schema="MB2_BASELINE_V1", status="completed", scope="SIMULATION_BASELINE_NOT_ACCEPTANCE",
                pipeline_settings=settings.as_dict(), rls_config=asdict(rls_settings()),
                simulation_calibration="flat bank and known fixed ay bias 0.05 m/s2; not available on raw replay",
                runs=runs, checks=checks, m9_output="m9-synthetic.json",
                unsupported_states=["bank", "grade", "ax_bias", "ay_bias"],
                pending=["M9-B torque handoff and independent scoring", "accuracy/convergence acceptance", "target ECU timing"])


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="generate deterministic simulation, failure and M9-A examples")
    demo.add_argument("--output", type=Path, required=True, help="new output directory; never overwrite an existing run")
    replay = commands.add_parser("replay", help="replay a declared MB-1 Member A export without truth inputs")
    for name in ("ego", "measured", "nominal", "manifest", "settings", "output"):
        replay.add_argument("--" + name, type=Path, required=True)
    args = parser.parse_args(argv)
    try:
        args.output.mkdir(parents=True, exist_ok=False)
    except OSError as error:
        parser.exit(2, f"Output directory must be new and writable: {error}\n")
    try:
        if args.command == "demo":
            result = run_demo(args.output)
        else:
            manifest = json.loads(args.manifest.read_text(encoding="utf-8"))
            settings_data = json.loads(args.settings.read_text(encoding="utf-8"))
            if not isinstance(manifest, dict) or not isinstance(settings_data, dict):
                raise ValueError("manifest and settings must be JSON objects")
            settings = PipelineSettings.from_dict(settings_data)
            run = run_replay(args.ego, args.measured, args.nominal, manifest, settings, args.output / "replay.csv")
            result = dict(schema="MB2_REPLAY_V1", status="completed", run=run,
                          settings=settings.as_dict(), manifest=manifest)
        _write_json(args.output / "summary.json", result)
    except (ValueError, OSError, KeyError, TypeError, RuntimeError) as error:
        _write_json(args.output / "error.json", dict(status="failed", error=str(error)))
        parser.exit(2, f"Baseline failed: {error}\n")
    print(json.dumps(dict(status="completed", summary=str((args.output / "summary.json").resolve()))))
    return result


if __name__ == "__main__":
    main()
