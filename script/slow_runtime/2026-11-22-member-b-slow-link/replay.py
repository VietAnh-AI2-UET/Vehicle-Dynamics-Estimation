"""Run the displayed B estimator, the M5 observer, and a separate M6 on raw simulation."""

import argparse
from collections import Counter
import csv
from dataclasses import asdict, replace
import gzip
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RESEARCH = HERE.parent / "state-b-guard-research"
sys.path.insert(0, str(RESEARCH))

from benchmarks import m3_m5_observation_study as upstream
from benchmarks.isolated_force_rls_study import dump, sha
from benchmarks.yaw_integral_m6_study import PREVIOUS, capture_source, raw_item, score
from vde.integrated_state_b import IntegratedProfile, JointNative
from vde.m3_m5_observation import M3M5Observer, ObservationPacket
from vde.yaw_credibility.grade_crossing import GradeCrossingSession
from vde.yaw_integral_m6 import YawIntegralM6, YawLearningPermit, nominal_signature


TARGET_CASES = ("straight", "cf_drop-s7801", "cr_drop-s7801")
PROFILE = IntegratedProfile(imu_rate_hz=100)
NATIVE_NAMES = JointNative.__dataclass_fields__["state_names"].default


def lateral_view(packet):
    """Project only exact marginals with legacy AY/wheel support, retaining the original packet for audit."""
    out = packet.estimate
    native, producer = out.native, out.bias_producer
    if not native.valid or native.state is None or native.covariance is None:
        return packet, "native_unqualified"
    if native.state_names != (*NATIVE_NAMES, "b_r"):
        return packet, "unrecognized_full_state_layout"
    if native.state != producer.joint_state or native.covariance != producer.joint_covariance:
        return packet, "full_state_does_not_match_producer"
    state, covariance = np.asarray(native.state), np.asarray(native.covariance)
    if (state.shape != (11,) or covariance.shape != (11, 11)
            or not np.isfinite(state).all() or not np.isfinite(covariance).all()
            or not np.allclose(covariance, covariance.T, atol=1e-12, rtol=0)
            or np.linalg.eigvalsh(covariance).min() < -1e-9):
        return packet, "invalid_full_covariance"
    # Existing M5 audits AY/wheel support. A separate admission contract is
    # required before using outputs that have assimilated gyro in this epoch.
    if ("gyro_raw" in producer.source_updates or "gyro_raw" in dict(producer.ay_bias.support)):
        return packet, "gyro_support_outside_M5_scope"
    marginal_state = tuple(native.state[:10])
    marginal_covariance = tuple(tuple(row[:10]) for row in native.covariance[:10])
    if marginal_state != producer.state or marginal_covariance != producer.covariance:
        return packet, "marginal_does_not_match_producer"
    lateral = replace(native, state=marginal_state, covariance=marginal_covariance, state_names=NATIVE_NAMES)
    return replace(packet, estimate=replace(out, native=lateral)), "exact_lateral_marginal"


def pack(packet, decision):
    return json.dumps(dict(packet=asdict(packet), decision=asdict(decision)), allow_nan=False) + "\n"


def capture(folder, name, dataset):
    folder.mkdir()
    audit = Counter()
    projection, original_reasons, gate_reasons, blockers, learning = (Counter() for _ in range(5))
    archive = folder / "packets.jsonl.gz"
    with upstream.no_reference_or_M6():
        settings, records = upstream.input_records(dataset, name, PROFILE.imu_rate_hz)
        previous = json.loads((capture_source(name, "continuous") / "metadata.json").read_text(encoding="utf-8"))
        assert json.loads(json.dumps(settings.as_dict())) == previous["settings"], (
            "Nominal settings differ from the prior comparison")
        first = records[0].sample
        nominal = settings.nominal
        session = GradeCrossingSession(settings, first, clock_id="research-bank-clock",
                                       end_t=records[-1].sample.raw.t, profile=PROFILE)
        temporal, richness = upstream.experimental_settings()
        original_gate = M3M5Observer(nominal, session.binding, temporal, richness)
        marginal_gate = M3M5Observer(nominal, session.binding, temporal, richness)
        evidence = session.backend.pilot.evidence.sensors
        permit = YawLearningPermit(session.binding, first.m3_epoch, nominal_signature(nominal),
                                   evidence.information_t, evidence.valid_until_t,
                                   "local:state-b-slow-link-research")
        learner = YawIntegralM6(nominal, permit)
        initial = asdict(learner.result())
        with (gzip.open(archive, "xt", encoding="utf-8", compresslevel=3) as packets,
              (folder / "capture.csv").open("x", encoding="utf-8", newline="") as capture_file,
              gzip.open(folder / "fits.jsonl.gz", "xt", encoding="utf-8", compresslevel=3) as fits):
            writer = None
            for record in records:
                sample = record.sample
                raw = sample.raw
                estimate = session.step(sample, record.road_slope)
                packet = ObservationPacket(sample, estimate, session.backend.pilot.evidence, session.parameters,
                                           session.clock_id)
                check = original_gate.update(packet)
                view, projection_reason = lateral_view(packet)
                decision = marginal_gate.update(view)
                assert estimate.m6_locked and not estimate.learning_allowed and estimate.parameter_version == 0
                assert decision.m6_locked and not decision.learning_allowed and decision.m6_updates == 0
                assert not check.gate_open  # Historical M5 expects the 10-element native layout.
                if decision.gate_open:
                    assert projection_reason == "exact_lateral_marginal"
                    assert decision.state_qualified and decision.correction_qualified
                    assert not decision.prediction and not decision.degraded and raw.t <= decision.valid_until_t

                # Always record the full B packet before giving M6 the raw-only view.
                line = pack(packet, decision)
                digest = hashlib.sha256(line.encode("utf-8")).hexdigest()
                packets.write(line)
                item = raw_item(json.loads(line), digest, archive)
                before = learner.result()
                result = learner.step(item)
                if not result.updated:
                    assert (result.theta, result.covariance, result.update_count) == (
                        before.theta, before.covariance, before.update_count)
                    audit["exact_freeze_skips"] += 1
                else:
                    assert decision.gate_open and decision.observation_added
                    assert result.window.end_t == raw.t and max(result.window.source_times) <= raw.t
                if result.attempted:
                    fits.write(json.dumps(asdict(result), allow_nan=False) + "\n")

                cf, cr = result.theta
                row = dict(t=raw.t, session=raw.frame_id.session_id, sensor_epoch=raw.frame_id.sensor_epoch,
                    cycle=raw.frame_id.cycle_id, clock_id=session.clock_id, m3_epoch=sample.m3_epoch,
                    coordinate=raw.coordinate_contract, parameter_version=estimate.parameter_version,
                    native_qualified=estimate.native.valid, native_reason=estimate.native.reason,
                    original_gate=check.gate_open, original_gate_reason=check.reason, projection=projection_reason,
                    gate_open=decision.gate_open, gate_reason=decision.reason,
                    state_qualified=decision.state_qualified, correction_qualified=decision.correction_qualified,
                    prediction=decision.prediction, degraded=decision.degraded,
                    valid_until_t=decision.valid_until_t, new_observation=decision.observation_added,
                    ay_corr=estimate.ay_corr.value, ay_source_t=estimate.ay_corr.source_t,
                    raw_gyro_source_t=item.yaw_rate.source_t, updated=result.updated, reason=result.reason,
                    update_count=result.update_count, quality=result.quality, Cf_m=cf, Cr_m=cr,
                    K_us=(nominal.lr_m / cf - nominal.lf_m / cr) / (nominal.lf_m + nominal.lr_m),
                    covariance=json.dumps(result.covariance), normalized_residual=result.normalized_residual,
                    source_window_end=result.window.end_t if result.window else None,
                    full_packet_sha256=digest, upstream_M6_locked=True, applied_to_M3=False)
                if writer is None:
                    writer = csv.DictWriter(capture_file, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                projection[projection_reason] += 1
                original_reasons[check.reason] += 1
                gate_reasons[decision.reason] += 1
                blockers.update(decision.blockers)
                learning[result.reason] += 1
                audit.update(frames=1, gate_open=decision.gate_open, updates=result.updated, attempts=result.attempted,
                             numerical=decision.numerical_available, state_qualified=decision.state_qualified,
                             ay_corr_available=estimate.ay_corr.available, original_gate_open=check.gate_open)

    assert audit["frames"] == previous["frames"]
    if name == "straight":
        assert records[-1].sample.raw.t - first.raw.t >= 60
        assert audit["gate_open"] == audit["updates"] == 0
    details = dict(counts=dict(audit), projection=dict(projection), original_gate_reasons=dict(original_reasons),
                   gate_reasons=dict(gate_reasons), gate_blockers=dict(blockers), m6_reasons=dict(learning))
    dump(folder / "runtime-audit.json", details)
    dump(folder / "metadata.json", dict(name=name, mode="grade_crossing_shadow_100hz", dataset=str(dataset),
        rate=PROFILE.imu_rate_hz, initial=initial, final=asdict(learner.result()), frames=audit["frames"],
        ego_sha256=previous["ego_sha256"], packets_sha256=sha(archive),
        previous_force_result=str(PREVIOUS / (name + "-continuous") / "metrics.json")))
    print(name, dict(audit), flush=True)
    return details


def main(output):
    output.mkdir(parents=True)
    results = []
    for name, dataset, rate, event in upstream.CASES:
        if name not in TARGET_CASES:
            continue
        assert rate == PROFILE.imu_rate_hz
        previous = json.loads((capture_source(name, "continuous") / "metadata.json").read_text(encoding="utf-8"))
        for name_on_disk, key in ((name + "-ego.csv", "ego_sha256"),
                                  ("vehicle-measured.csv", "measured_sha256")):
            assert sha(dataset / name_on_disk) == previous[key]
        folder = output / name
        results.append((folder, name, event, capture(folder, name, dataset)))
    assert len(results) == len(TARGET_CASES)
    # The three runtime streams and their files are closed before any GT scoring.
    metrics = [dict(score(folder, name, event), event_t=event,
                    evidence=details, capture_sha256=sha(folder / "capture.csv"))
               for folder, name, event, details in results]
    dump(output / "summary.json", dict(profile=asdict(PROFILE), steps="GradeCrossingSession → M5 → isolated yaw-integral M6",
         UI_M6_locked=True, M3_feedback=False, captures_closed_before_scoring=True, results=metrics))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    main(parser.parse_args().output.resolve())
