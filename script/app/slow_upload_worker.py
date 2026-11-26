"""Run the slow estimator on uploaded simulator observations.

This module is a separate process so the exact research B/M5 implementation
cannot change imports, nominal parameters or estimation state in the Dash app.
Its only inputs are original measurements and the declared nominal set.
"""

import argparse
import csv
from dataclasses import asdict, replace
import gzip
from hashlib import sha256
import json
from math import radians
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

from script.sim.slow_inputs import TILT
from .slow_output_fit import refine_candidate


ROOT = Path(__file__).resolve().parents[2]
ALGORITHM = ROOT / "script/slow_runtime/2026-11-24-member-b-slow-inertia-observability"
RULES = dict(subwindow_s=.1, try_period_s=.05, confirm_max_wall_s=3.,
             confirm_stiffness_agreement_fraction=.08, confirm_inertia_agreement_m2=.12,
             max_speed_span_mps=1.5, minimum_speed_mps=8., min_slip_speed_rms_mps=.025,
             minimum_column_singular_ratio=.06, axle_force_speed_noise=.75,
             stiffness_bounds=(10., 100.), inertia_bounds=(1.3, 1.9))
VARIANT = dict(window_s=1.2, forgetting=.7, inertia="joint")
FIT = dict(min_speed_mps=8., max_speed_span_mps=.5, yaw_sigma_radps=.001, force_sigma_mps2=.05)
STATIC = dict(samples=100, max_speed_mps=.15, expiry_s=220.)
DETECTOR = dict(check_s=.1, support_s=1.2, witness_s=.4, source_gap_s=.05,
                consecutive_high=2, consecutive_low=3, minimum_spacing_s=2.6)
LIMITS = dict(yaw_rmse=.0025, force_rmse=.075, yaw_drift=.0008, force_drift=.032)
THRESHOLD = .014791951243640838


def capture_inputs(folder, ego, nominal, identity, prior):
    base = prior.synthetic_settings("straight")
    profile = prior.link.IntegratedProfile(imu_rate_hz=100)
    settings = replace(base, nominal=nominal,
                       ekf=replace(base.ekf, yaw_variance=radians(profile.gyro_std_degs) ** 2))
    frames = list(prior.read_inputs(ego, identity, settings.ekf.coordinate_contract))
    if not frames:
        raise ValueError("Tệp ego trống.")
    first = frames[0].sample
    session = prior.link.GradeCrossingSession(
        settings, first, clock_id=TILT["capture_clock"], end_t=frames[-1].sample.raw.t, profile=profile)
    gate = prior.link.M3M5Observer(nominal, session.binding, *prior.link.upstream.experimental_settings())
    evidence = session.backend.pilot.evidence
    trace = folder / "trace.csv"
    packets = folder / "packets.jsonl.gz"
    with (trace.open("x", newline="", encoding="utf-8") as f,
          gzip.open(packets, "xt", encoding="utf-8", compresslevel=3) as archive):
        writer = csv.writer(f)
        writer.writerow(("t", "gate_open", "packet_sha256"))
        for item in frames:
            sample = item.sample
            estimate = session.step(sample, item.road_slope)
            packet = prior.link.ObservationPacket(sample, estimate, evidence, session.parameters, session.clock_id)
            admitted, projection = prior.admitted_view(packet)
            decision = gate.update(admitted)
            assert not decision.gate_open or projection == "exact_lateral_marginal"
            line = prior.link.pack(packet, decision)
            archive.write(line)
            writer.writerow((sample.raw.t, decision.gate_open, sha256(line.encode("utf-8")).hexdigest()))
    runtime = folder / "runtime.json"
    prior.write_json(runtime, dict(nominal=asdict(nominal)))
    return len(frames), (trace, packets, runtime)


def verify_tilt(tilt, ego_hash):
    # Newly generated companions bind themselves to the specific ego file.
    # Archived observations declare the shared clock/epoch instead.
    with tilt.open(newline="", encoding="utf-8-sig") as f:
        reader = csv.DictReader(f)
        columns = {"sensor_clock", "capture_clock", "epoch", "source_t", "arrive_t", "valid_until_t",
                   "angle_rad", "sigma_rad"}
        if not columns.issubset(reader.fieldnames or ()):
            raise ValueError("Tệp độ nghiêng thiếu cột nguồn đo theo định dạng mô phỏng.")
        if "ego_sha256" in reader.fieldnames and any(row["ego_sha256"] != ego_hash for row in reader):
            raise ValueError("Tệp độ nghiêng và tệp ego không thuộc cùng lượt mô phỏng. "
                             "Tải lại cả hai tệp từ cùng thư mục kết quả M10.")


def forecast_factory(rows, nominal, fit, seconds, minimum_speed):
    from transition import Draft, window_statistics
    from motion import Accepted

    frames = []
    for row in rows:
        frame = dict(identity=row["identity"], oldest=row["oldest"])
        sample = row["sample"]
        if sample is not None and sample[0] > minimum_speed:
            speed, steer, gravity, yaw, force = sample
            frame.update(speed=speed, steer=steer, g=gravity, channels=(yaw, force),
                         tilt_status="qualified_tilt")
        frames.append(frame)

    def check(candidate, stamp, identity):
        estimate = Accepted(candidate.stamp, 0, identity, *map(float, candidate.theta))
        draft = Draft(estimate, {}, "profile_used", dict(validation_start_tick=candidate.second.first,
                                                        validated_tick=candidate.stamp))
        proof = window_statistics(draft, frames, stamp, seconds, nominal, fit)
        return None if proof is None else dict(
            proof, failed_metrics=[name for name, limit in LIMITS.items() if proof["metrics"][name] > limit])

    return check


def replay_parameters(output, rows, nominal, options, replay):
    from fit_region import response
    from inertia_witness import InertiaWitnessLearner
    import causal_marker

    with patch.object(causal_marker, "make_witness", forecast_factory):
        evidence = causal_marker.raw_evidence(rows, nominal, options, RULES, DETECTOR, LIMITS)
    prepared = replay.windows(rows, nominal, RULES, replay.tick(VARIANT["window_s"]), True)
    forecast = forecast_factory(rows, nominal, FIT, .4, RULES["minimum_speed_mps"])
    events, markers, repeated, comparisons = [], [], [], []

    def refine(candidate):
        return refine_candidate(candidate, rows, nominal, FIT, RULES, .01, response)

    def learner(*args):
        return InertiaWitnessLearner(
            *args, rows=rows, forecast=forecast, limits=LIMITS, threshold=THRESHOLD, restart=True,
            witness_duration=40, maximum_wait=300, recheck=5, shift=.07, note_event=events.append,
            policy="raw-150", evidence=evidence, raw_plan=DETECTOR, marker_log=markers.append,
            repeat_log=repeated.append, review_mode="balanced", weights=(0., .5, 1.),
            comparison_log=comparisons.append, refine=refine)

    base_receipt = replay.receipt

    def receipt(rows, first, second, stamp, adapter, rho):
        record = base_receipt(rows, first, second, stamp, adapter, rho)
        return dict(record, **adapter.publication)

    with patch.object(replay, "Learner", learner), patch.object(replay, "receipt", receipt):
        replay.replay(output, rows, nominal, VARIANT, RULES, prepared, options.warm, align_steer=True)


def run(ego, measured, nominal_path, tilt, output):
    # The old verification runs and their generated results are not runtime inputs.
    sys.path.insert(0, str(ALGORITHM))
    from run_inertia_replay import prior, replay
    from benchmarks.member_a_adapter import read_nominal, simulator_manifest
    from tilt_source import read_tilt

    options = SimpleNamespace(experiment=dict(tilt_sensor=TILT, static_bias=STATIC, fit=FIT),
                              conf=dict(gyro_static_samples=100), warm=.5)
    with prior.estimation_guard():
        ego_hash = prior.link.sha(ego)
        verify_tilt(tilt, ego_hash)
        try:
            if not read_tilt(tilt, TILT):
                raise ValueError("Tệp quan sát độ nghiêng trống.")
        except (AssertionError, KeyError, TypeError):
            raise ValueError("Tệp độ nghiêng sai đồng hồ, dấu thời gian, hạn hiệu lực hoặc cấu hình 50 Hz.") from None
        identity = "slow-upload:" + ego_hash[:20]
        base = prior.synthetic_settings("straight")
        manifest = simulator_manifest(session_id=identity, coordinate_contract=base.ekf.coordinate_contract,
                                      vehicle_id="ui-vehicle", nominal_set_id="uploaded-nominal")
        nominal = read_nominal(measured, nominal_path, manifest).parameters
        output.mkdir()
        source = output / "source"
        source.mkdir()
        frames, files = capture_inputs(source, ego, nominal, identity, prior)
        prior.write_json(output / "capture-seal.json", dict(
            source=str(source), sensor=str(tilt), frames=frames,
            files={str(path): prior.link.sha(path) for path in (*files, tilt)}))
        nominal, rows = replay.collect(output, options)
        replay_parameters(output / "estimate", rows, nominal, options, replay)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("ego", "measured", "nominal", "tilt", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    try:
        run(args.ego, args.measured, args.nominal, args.tilt, args.output)
    except (ValueError, OSError) as error:
        print(error, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
