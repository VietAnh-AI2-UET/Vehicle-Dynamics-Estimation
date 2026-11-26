"""Existing-data shadow replay. Frozen policy; references only after capture."""
import argparse
from collections import Counter
from contextlib import contextmanager
import csv
from dataclasses import asdict, replace
from datetime import datetime, timezone
import gzip
import hashlib
import io
import json
from pathlib import Path
from time import perf_counter
from unittest.mock import patch
from zipfile import ZipFile

import numpy as np

from .bank_m3_io import scoring_references, table
from .m5_m10_replay import experimental_settings
from .simulation_estimates_study import prepare
from vde.integrated_state_b import IntegratedProfile
from vde.m3_m5_observation import M3M5Observer, ObservationSession
from vde.parameter_rls import CorneringRLS

RESEARCH = Path(__file__).resolve().parents[1]
ROOT = RESEARCH.parents[1]
REPORT = ROOT / '.internal-reports/2026-11-19-m3-m5-observation'
FIELDS = ('vy', 'beta', 'yaw', 'bank', 'gravity', 'ay_bias', 'ay_corr', 'yaw_bias', 'ax_bias')
CASES = (
    ('straight', ROOT / 'data/sim/straight', 100, None),
    *((name + '-s8601', RESEARCH / '.internal-reports/ay-bias-pilot/heldout/datasets' / (name + '-s8601'),
       50 if name == 'imu50_step' else 100, 22.)
      for name in ('combined_drift', 'bank_and_bias_step', 'imu50_step')),
    *((name + '-s7801', RESEARCH / '.internal-reports/simulation-estimates/heldout/datasets' / (name + '-s7801'),
       100, 18.) for name in ('cf_drop', 'cr_drop', 'iz_low')),
)


def dump(path, obj):
    with path.open('x', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, indent=2, allow_nan=False)


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


@contextmanager
def no_reference_or_M6():
    original, original_io, original_path = open, io.open, Path.open
    def checked(fn, file, *args, **kwargs):
        if isinstance(file, (str, bytes, Path)):
            name = str(file).lower()
            if name.endswith(('-gt.csv', '-sim-truth.csv', 'vehicle-reference.csv')):
                raise AssertionError('Scoring-only file opened before capture closed')
        return fn(file, *args, **kwargs)
    def forbidden(*args, **kwargs):
        raise AssertionError('M6 constructor/update forbidden in shadow observer')
    with patch('builtins.open', lambda *a, **kw: checked(original, *a, **kw)), \
         patch('io.open', lambda *a, **kw: checked(original_io, *a, **kw)), \
         patch.object(Path, 'open', lambda *a, **kw: checked(original_path, *a, **kw)), \
         patch.object(CorneringRLS, '__init__', forbidden), patch.object(CorneringRLS, 'update', forbidden):
        yield


def freeze(output):
    paths = sorted(list((RESEARCH / 'vde').glob('*.py')) + [
        RESEARCH / 'benchmarks/m3_m5_observation_study.py',
        RESEARCH / 'benchmarks/m5_m10_replay.py', RESEARCH / 'benchmarks/bank_m3_io.py',
        RESEARCH / 'benchmarks/simulation_estimates_io.py', RESEARCH / 'benchmarks/simulation_estimates_study.py',
        RESEARCH / 'tests/test_m3_m5_observation.py', REPORT / 'protocol.json'])
    frozen = dict(utc=datetime.now(timezone.utc).isoformat(),
        files={str(p.relative_to(ROOT)): sha(p) for p in paths},
        temporal=asdict(experimental_settings()[0]), richness=asdict(experimental_settings()[1]),
        cases=[(n, str(d), hz, ev) for n, d, hz, ev in CASES],
        interpretation='targeted replay of existing seeds, not a new held-out accuracy claim')
    dump(output / 'source-frozen.json', frozen)
    with ZipFile(output / 'source-frozen.zip', 'x') as z:
        for path in paths:
            z.write(path, str(path.relative_to(ROOT)))
    return frozen


def input_records(dataset, name, rate):
    settings, records, *_ = prepare(dataset, name)
    if rate == 50:
        changed, held = [], None
        for rec in records:
            s, raw = rec.sample, rec.sample.raw
            if raw.frame_id.cycle_id % 2 == 0:
                held = raw.ax, raw.ay, raw.ego.r
            changed.append(replace(rec, sample=replace(s, raw=replace(raw, ax=held[0], ay=held[1],
                ego=replace(raw.ego, r=held[2])))))
        records = changed
    return settings, records


def capture(folder, name, dataset, rate, mode):
    folder.mkdir(parents=True, exist_ok=False)
    rows, registry, faults = [], {}, []
    audit = dict(frames=0, available_checks=0, unknown_checks=0, PSD_checks=0,
        prediction_open=0, degraded_open=0, M6_updates=0, M6_locked=True,
        GT_IO_blocked=True, native_objects_retained=True, nuisance_parameters_nominal=True)
    consumed = dict(ay=set(), wheel_yaw=set())
    observed = {k: set() for k in ('ay', 'wheel_0', 'wheel_1', 'wheel_2', 'wheel_3', 'speed', 'steer')}
    started = perf_counter()
    with no_reference_or_M6():
        settings, records = input_records(dataset, name, rate)
        temporal, richness = experimental_settings()
        session = ObservationSession(settings, records[0].sample, temporal=temporal, richness=richness,
            mode=mode, clock_id='research-bank-clock', end_t=records[-1].sample.raw.t,
            profile=IntegratedProfile(imu_rate_hz=rate))
        fault_gates = {key: M3M5Observer(settings.nominal, session.runtime.binding, temporal, richness)
                       for key in ('missing', 'wrong_clock', 'expired', 'projection')} if name == 'combined_drift-s8601' else {}
        with (folder / 'capture.csv').open('x', newline='', encoding='utf-8') as f, \
             gzip.open(folder / 'packets.jsonl.gz', 'xt', encoding='utf-8', compresslevel=3) as packets:
            writer = None
            for rec in records:
                packet, d = session.step(rec.sample, rec.road_slope)
                out, raw = packet.estimate, packet.sample.raw
                assert packet.sample is rec.sample
                assert out.native.state is out.bias_producer.state and out.native.covariance is out.bias_producer.covariance
                assert out.parameter_version == 0 and out.m6_locked and not out.learning_allowed
                assert out.bias_producer.m6_updates == d.m6_updates == 0 and not d.learning_allowed
                assert not d.gate_open or d.state_qualified and d.correction_qualified and not d.prediction and not d.degraded
                if out.native.covariance is not None:
                    assert np.linalg.eigvalsh(out.native.covariance).min() >= -1e-9
                    assert tuple(out.native.state[4:8]) == (1., 1., 1., 0.)
                    audit['PSD_checks'] += 1
                values = dict(ay=raw.ay, speed=raw.ego.v, steer=packet.sample.steering_wheel_angle)
                values.update({'wheel_' + str(i): w for i, w in enumerate(raw.ego.wheels)})
                for key, signal in values.items():
                    if signal.valid: observed[key].add(signal.source_t)
                for key in out.bias_producer.source_updates:
                    consumed[key].add(raw.ay.source_t if key == 'ay' else max(w.source_t for w in raw.ego.wheels))
                row = dict(t=d.t, session=raw.frame_id.session_id, sensor_epoch=raw.frame_id.sensor_epoch,
                    cycle=raw.frame_id.cycle_id, m3_epoch=packet.sample.m3_epoch, clock_id=packet.clock_id,
                    coordinate=raw.coordinate_contract, gate_open=d.gate_open, reason=d.reason,
                    blockers=json.dumps(d.blockers), numerical=d.numerical_available, prediction=d.prediction,
                    degraded=d.degraded, native_qualified=d.native_qualified, state_qualified=d.state_qualified,
                    correction_qualified=d.correction_qualified, dwell=d.dwell_frames, observations=d.observations,
                    observation_added=d.observation_added, strength=d.strength, singular_ratio=d.singular_ratio,
                    variation=d.variation, oldest_source_t=d.oldest_source_t, valid_until_t=d.valid_until_t,
                    source_support=json.dumps(d.support), source_updates=','.join(out.bias_producer.source_updates),
                    ay_distinct_consumed=len(consumed['ay']), wheel_distinct_consumed=len(consumed['wheel_yaw']),
                    parameter_version=0, M6_updates=0, M6_locked=True, learning_allowed=False,
                    raw_ay=raw.ay.value, ay_source_t=raw.ay.source_t, speed=raw.ego.v.value,
                    wheel_source_t=max(w.source_t for w in raw.ego.wheels),
                    continuity=getattr(out.bias_producer, 'continuity', 'normal'),
                    native_reason=out.native.reason, specific_ay=d.specific_ay.value,
                    physical_design=json.dumps(d.physical_design))
                for key in FIELDS:
                    ch = getattr(out, key)
                    row[key] = ch.value
                    for attr in ('quality', 'reason', 'variance', 'source_t', 'information_t', 'valid_until_t'):
                        row[key + '_' + attr] = getattr(ch, attr)
                    ev = hashlib.sha256(repr(ch.evidence).encode()).hexdigest() if ch.evidence else None
                    row[key + '_evidence_id'] = ev
                    if ev: registry[ev] = ch.evidence
                    if ch.available:
                        assert ch.information_t <= ch.source_t <= out.t <= ch.valid_until_t and ch.evidence
                        audit['available_checks'] += 1
                    else:
                        assert ch.value is ch.variance is None
                        audit['unknown_checks'] += 1
                # Full original sample/result/evidence/parameter snapshot + native
                # covariance/cross terms at EVERY frame, compressed without rounding.
                packets.write(json.dumps(dict(packet=asdict(packet), decision=asdict(d)), allow_nan=False) + '\n')
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(row)); writer.writeheader()
                writer.writerow(row)
                rows.append(row)
                audit['frames'] += 1
                for key, gate in fault_gates.items():
                    changed = packet
                    if d.t >= 11.:
                        e = packet.model_evidence
                        if key == 'missing': e = None
                        if key == 'wrong_clock': e = replace(e, sensors=replace(e.sensors, binding=replace(e.sensors.binding, clock_id='wrong-clock')))
                        if key == 'expired': e = replace(e, valid_until_t=10.99)
                        if key == 'projection': e = replace(e, bank_only_projection=False)
                        changed = replace(packet, model_evidence=e)
                    fd = gate.update(changed)
                    if d.t >= 11.:
                        assert not fd.gate_open and not fd.state_qualified
                        faults.append(dict(t=d.t, fault=key, numerical=fd.numerical_available, reason=fd.reason, blockers=fd.blockers))
        # Both capture handles closed before leaving the reference I/O guard.
        metadata = dict(name=name, dataset=str(dataset), mode=mode, rate=rate, frames=len(rows),
            ego_sha256=sha(dataset / (name + '-ego.csv')), measured_sha256=sha(dataset / 'vehicle-measured.csv'),
            nominal_sha256=sha(ROOT / 'data/ui-online-local/nominal-override.csv'), settings=settings.as_dict(),
            model_evidence=asdict(session.runtime.backend.pilot.evidence), evidence_registry=registry,
            observed_distinct_source_times={k: len(v) for k, v in observed.items()},
            consumed_distinct_source_times={k: len(v) for k, v in consumed.items()},
            assimilated_measurement_families=['AY_raw', 'wheel_yaw_from_four_wheels'],
            controls=['vehicle_speed', 'steering'], correction_additional_independent_measurements=0,
            packets='packets.jsonl.gz: full original DTO at every frame; no covariance padding',
            capture_seconds=perf_counter() - started, fault_schedule='consumer evidence fault from t=11; not M3/plant input',
            raw_and_derived_independence='seven raw channels are not seven independent lateral constraints')
        dump(folder / 'metadata.json', metadata)
        dump(folder / 'runtime-audit.json', audit)
        if faults:
            dump(folder / 'evidence-faults.json', dict(rows=faults,
                summary={key: dict(frames=sum(f['fault'] == key for f in faults),
                    numerical=sum(f['fault'] == key and f['numerical'] for f in faults),
                    opens=0, reasons=dict(Counter(f['reason'] for f in faults if f['fault'] == key))) for key in fault_gates}))
    return rows, metadata


def score(folder, rows, dataset, name, event):
    # This is the first scoring/reference I/O, after capture has CLOSED.
    refs = scoring_references(dataset, name)
    gt = table(dataset / (name + '-gt.csv'))
    assert len(refs) == len(gt) == len(rows)
    assert all(r['t'] == float(g['t']) == float(f['t']) for r, g, f in zip(rows, gt, refs))
    t = np.array([r['t'] for r in rows])
    truth = dict(vy=np.array([float(g['Ego lateral velocity']) for g in gt]),
        yaw=np.radians([float(g['Ego yaw rate']) for g in gt]),
        beta=np.arctan2([float(g['Ego lateral velocity']) for g in gt], [float(g['Ego forward velocity']) for g in gt]),
        bank=np.array([float(f['bank_ref']) for f in refs]), ay_bias=np.array([float(f['b_ay_ref']) for f in refs]),
        ay_corr=np.array([float(f['ay_ref']) for f in refs]))
    truth['gravity'] = 9.81 * np.sin(truth['bank'])
    truth['specific_ay'] = truth['ay_corr'] + truth['gravity']
    masks = {key: np.array([bool(r[key]) for r in rows]) for key in ('numerical', 'prediction', 'degraded', 'state_qualified', 'gate_open')}
    windows = [('whole', 0., float('inf')), ('after10s', 10., float('inf'))]
    if event is not None:
        windows += [('event_transient', event, event + 6.), ('late', event + 6., float('inf'))]
    metrics = []
    for window, lo, hi in windows:
        wm = (t >= lo) & (t < hi)
        selected = [r for r, keep in zip(rows, wm) if keep]
        entry = dict(window=window, frames=len(selected),
            coverage_pct={key: float(100 * (mask & wm).sum() / wm.sum()) for key, mask in masks.items()},
            reasons=dict(Counter(r['reason'] for r in selected)),
            all_blockers=dict(Counter(why for r in selected for why in json.loads(r['blockers']))),
            quality={key: dict(Counter(r[key + '_quality'] for r in selected)) for key in FIELDS},
            distinct_admitted_observations=sum(r['observation_added'] for r in selected),
            max_strength=max((r['strength'] for r in selected if r['strength'] is not None), default=None),
            max_variation=max((r['variation'] for r in selected if r['variation'] is not None), default=None),
            scores={})
        for mask_name in ('numerical', 'state_qualified', 'gate_open'):
            entry['scores'][mask_name] = {}
            for key, ref in truth.items():
                a = np.array([r[key] if r[key] is not None else np.nan for r in rows])
                good = wm & masks[mask_name] & np.isfinite(a) & np.isfinite(ref)
                errors = a[good] - ref[good]
                scale = 180 / np.pi if key in ('beta', 'yaw', 'bank') else 1.
                entry['scores'][mask_name][key] = dict(n=int(good.sum()),
                    rmse=float(np.sqrt(np.mean(errors ** 2)) * scale) if len(errors) else None,
                    max_abs=float(np.max(abs(errors)) * scale) if len(errors) else None)
        qualified = masks['state_qualified'] & wm
        bank = np.array([r['bank'] if r['bank'] is not None else np.nan for r in rows])
        vy = np.array([r['vy'] if r['vy'] is not None else np.nan for r in rows])
        entry['uncaught_error_diagnostics'] = dict(
            qualified_bank_error_above_PRD_half_degree=int((qualified & (abs(bank - truth['bank']) > np.radians(.5))).sum()),
            qualified_vy_error_above_diagnostic_0_1_mps=int((qualified & (abs(vy - truth['vy']) > .1)).sum()),
            interpretation='offline scores only; neither threshold nor mask is fed to gate')
        metrics.append(entry)
    dump(folder / 'metrics.json', metrics)
    return metrics


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    frozen = freeze(args.output)
    all_metrics = []
    for name, dataset, rate, event in CASES:
        for mode in ('integrated', 'continuous'):
            folder = args.output / (name + '-' + mode)
            rows, metadata = capture(folder, name, dataset, rate, mode)
            metrics = score(folder, rows, dataset, name, event)
            all_metrics.append(dict(case=name, mode=mode, rate=rate, metrics=metrics,
                observed_sources=metadata['observed_distinct_source_times'],
                consumed_sources=metadata['consumed_distinct_source_times']))
            print(json.dumps(dict(case=name, mode=mode, frames=len(rows),
                seconds=round(metadata['capture_seconds'], 2),
                whole=metrics[0]['coverage_pct'], reasons=metrics[0]['reasons'])), flush=True)
    assert all(sha(ROOT / p) == h for p, h in frozen['files'].items()), 'Source changed during frozen replay'
    dump(args.output / 'metrics.json', all_metrics)


if __name__ == '__main__':
    main()
