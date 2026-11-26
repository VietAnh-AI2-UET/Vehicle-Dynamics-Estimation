"""Frozen 100Hz fixed-M3 M6 trial. Capture first, score afterwards; never UI."""
import argparse
from bisect import bisect_right
from collections import Counter
from contextlib import contextmanager
import csv
from dataclasses import asdict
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
from .m6_demo import rls_settings
from .observation_packet_io import packets
from vde.integrated_state_b import IntegratedSession
from vde.isolated_force_rls import IsolatedForceExperiment, IsolatedPermit
from vde.lateral_calibration import SensorBinding
from vde.parameter_rls import CorneringRLS
from vde.state_continuity import ContinuousSession
from vde.state_pipeline import PipelineSettings

RESEARCH = Path(__file__).resolve().parents[1]
ROOT = RESEARCH.parents[1]
REPORT = ROOT / '.internal-reports/2026-11-20-m6-isolated-100hz'
OLD = RESEARCH / '.internal-reports/m3-m5-observation'
CASES = (('straight', None), ('turn_step-s8601', 22.), ('bank_and_bias_step-s8601', 22.),
         ('cf_drop-s7801', 18.), ('cr_drop-s7801', 18.), ('iz_low-s7801', 18.))


def dump(path, value):
    with path.open('x', encoding='utf-8') as f:
        json.dump(value, f, ensure_ascii=False, indent=2, allow_nan=False)


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''): h.update(b)
    return h.hexdigest()


@contextmanager
def capture_guard():
    original, original_io, original_path = open, io.open, Path.open
    def checked(fn, file, *args, **kwargs):
        if isinstance(file, (str, bytes, Path)):
            name = str(file).lower()
            if (name.endswith(('-gt.csv', '-sim-truth.csv', 'vehicle-reference.csv', 'vehicle-true.csv', '-disturbance.csv'))
                    or name.endswith(('.yaml', '.yml'))):
                raise AssertionError('GT/reference/truth/config opened during fixed-M3 M6 capture')
        return fn(file, *args, **kwargs)
    def forbidden(*args, **kwargs):
        raise AssertionError('No legacy ay_corr-as-force update or live M3 constructor during fixed-M3 replay')
    with patch('builtins.open', lambda *a, **kw: checked(original, *a, **kw)), \
         patch('io.open', lambda *a, **kw: checked(original_io, *a, **kw)), \
         patch.object(Path, 'open', lambda *a, **kw: checked(original_path, *a, **kw)), \
         patch.object(CorneringRLS, 'update', forbidden), \
         patch.object(IntegratedSession, '__init__', forbidden), patch.object(ContinuousSession, '__init__', forbidden):
        yield


def capture_source(name, mode):
    if name.startswith('turn_step'):
        return OLD / 'excitation-20261119' / (name + '-100-' + mode)
    return OLD / 'run-20261119' / (name + '-' + mode)


def freeze(output):
    previous = json.loads((OLD / 'run-20261119/source-frozen.json').read_text(encoding='utf-8'))
    assert all(sha(ROOT / p) == h for p, h in previous['files'].items()), 'Previous M3/M5 implementation changed'
    sources = list((RESEARCH / 'vde').glob('*.py')) + [
        RESEARCH / 'benchmarks/isolated_force_rls_study.py', RESEARCH / 'benchmarks/observation_packet_io.py',
        RESEARCH / 'benchmarks/m5_m10_replay.py', RESEARCH / 'benchmarks/m6_demo.py',
        RESEARCH / 'tests/test_isolated_force_rls.py', REPORT / 'protocol.json']
    inputs = {}
    for name, _ in CASES:
        for mode in ('integrated', 'continuous'):
            folder = capture_source(name, mode)
            inputs[str(folder)] = {p: sha(folder / p) for p in ('packets.jsonl.gz', 'metadata.json', 'capture.csv')}
    frozen = dict(utc=datetime.now(timezone.utc).isoformat(),
        files={str(p.relative_to(ROOT)): sha(p) for p in sources}, input_captures=inputs,
        rls=asdict(rls_settings()), temporal=asdict(experimental_settings()[0]), richness=asdict(experimental_settings()[1]),
        previous_source_files_verified=len(previous['files']), protocol_sha256=sha(REPORT / 'protocol.json'))
    dump(output / 'source-frozen.json', frozen)
    with ZipFile(output / 'source-frozen.zip', 'x') as z:
        for p in sources: z.write(p, str(p.relative_to(ROOT)))
    return frozen


def capture(output, name, mode):
    folder = output / (name + '-' + mode)
    folder.mkdir(exist_ok=False)
    source = capture_source(name, mode)
    started = perf_counter()
    audit = dict(frames=0, updates=0, exact_freeze_skips=0, upstream_parameter_version=0,
        upstream_M6_updates=0, upstream_UI_locked=True, M5_exact_parity=True, input_DTO_lossless=True,
        theta_in_bounds=True, covariance_PSD=True, duplicate_raw_endpoints=0,
        live_M3_constructors_prohibited=True, legacy_force_API_prohibited=True, GT_IO_blocked=True)
    used_endpoints = set()
    reasons = Counter()
    with capture_guard():
        meta = json.loads((source / 'metadata.json').read_text(encoding='utf-8'))
        assert meta['rate'] == 100, 'This authorization is only for 100Hz IMU input'
        settings = PipelineSettings.from_dict(meta['settings'])
        stream = iter(packets(source / 'packets.jsonl.gz'))
        first_packet, first_decision = next(stream)
        permit = IsolatedPermit(SensorBinding.from_sample(first_packet.sample, first_packet.clock_id),
            first_packet.sample.m3_epoch, first_packet.model_evidence.nominal_signature,
            first_packet.model_evidence.information_t, first_packet.model_evidence.valid_until_t,
            'local:user-authorized-isolated-M6-100Hz-no-feedback')
        experiment = IsolatedForceExperiment(settings.nominal, permit, *experimental_settings(), rls_settings())
        initial = asdict(experiment.estimator.result())
        def entries():
            yield first_packet, first_decision
            yield from stream
        with (folder / 'capture.csv').open('x', encoding='utf-8', newline='') as f, \
             gzip.open(folder / 'force-observations.jsonl.gz', 'xt', encoding='utf-8', compresslevel=3) as obsfile:
            writer = None
            for packet, old_decision in entries():
                before = experiment.estimator.result()
                native_before = repr((packet.estimate.native, packet.parameters, packet.estimate.bias_producer))
                d, step = experiment.step(packet)
                assert json.loads(json.dumps(asdict(d))) == old_decision, 'M5 mask or evidence changed in M6 trial'
                assert repr((packet.estimate.native, packet.parameters, packet.estimate.bias_producer)) == native_before
                assert packet.estimate.m6_locked and not packet.estimate.learning_allowed and packet.parameters.version == 0
                assert packet.estimate.bias_producer.m6_updates == 0 and not step.applied_to_M3
                result = step.result
                if not result.updated:
                    assert result.theta == before.theta and result.covariance == before.covariance
                    audit['exact_freeze_skips'] += 1
                else:
                    assert d.gate_open and d.observation_added and d.state_qualified and not d.prediction and not d.degraded
                    audit['updates'] += 1
                assert all(10 <= x <= 100 for x in result.theta) and np.linalg.eigvalsh(result.covariance).min() > 0
                obs = step.interval
                if obs:
                    endpoints = (obs.source_start_t, obs.source_end_t)
                    assert not any(t in used_endpoints for t in endpoints)
                    used_endpoints.update(endpoints)
                    assert obs.valid_until_t >= packet.sample.raw.t
                    obsfile.write(json.dumps(dict(interval=asdict(obs), result=asdict(step),
                        prior_theta=before.theta, prior_covariance=before.covariance), allow_nan=False) + '\n')
                std = np.sqrt(np.diag(result.covariance))
                row = dict(t=packet.sample.raw.t, session=d.frame_id.session_id, sensor_epoch=d.frame_id.sensor_epoch,
                    cycle=d.frame_id.cycle_id, m3_epoch=d.m3_epoch, clock_id=d.clock_id,
                    gate_open=d.gate_open, gate_reason=d.reason, observation_added=d.observation_added,
                    numerical=d.numerical_available, state_qualified=d.state_qualified, prediction=d.prediction, degraded=d.degraded,
                    updated=result.updated, reason=step.reason, update_count=result.update_count,
                    Cf_m=result.theta[0], Cr_m=result.theta[1], covariance=json.dumps(result.covariance),
                    conditional_std_Cf=float(std[0]), conditional_std_Cr=float(std[1]),
                    K_us=(settings.nominal.lr_m/result.theta[0] - settings.nominal.lf_m/result.theta[1]) / (settings.nominal.lf_m+settings.nominal.lr_m),
                    interval_start=obs.source_start_t if obs else None, interval_end=obs.source_end_t if obs else None,
                    specific_force_avg=obs.response[0] if obs else None, yaw_accel_avg=obs.response[1] if obs else None,
                    force_regressor=json.dumps(obs.regressor) if obs else None,
                    residual_covariance_bound=json.dumps(step.residual_bound), noise_covariance=json.dumps(step.noise_covariance),
                    M3_parameter_version=0, M3_nominal_readonly=True, upstream_UI_M6_locked=True,
                    applied_to_M3=False, parameter_scope='isolated_point_trial',
                    uncertainty_scope=step.covariance_kind)
                if writer is None: writer = csv.DictWriter(f, fieldnames=list(row)); writer.writeheader()
                writer.writerow(row)
                reasons[step.reason] += 1
                audit['frames'] += 1
        assert audit['frames'] == meta['frames']
        dump(folder / 'runtime-audit.json', audit)
        dump(folder / 'metadata.json', dict(name=name, mode=mode, source=str(source), dataset=meta['dataset'],
            input_sha256=sha(source / 'packets.jsonl.gz'), initial=initial, final=asdict(experiment.estimator.result()),
            permit=asdict(permit), nominal=asdict(settings.nominal), rate=100,
            scope='M6 learns in isolated consumer only; fixed M3 capture unchanged, UI remains locked',
            capture_seconds=perf_counter()-started, reasons=dict(reasons), paired_raw_endpoints=len(used_endpoints)))
    print(json.dumps(dict(case=name, mode=mode, frames=audit['frames'], updates=audit['updates'],
        seconds=round(perf_counter()-started, 2), final=experiment.estimator.result().theta)), flush=True)


def score(folder, name, event):
    """No data from this function is returned to a runtime/permit/gate."""
    meta = json.loads((folder / 'metadata.json').read_text(encoding='utf-8'))
    dataset = Path(meta['dataset'])
    rows = table(folder / 'capture.csv')
    refs = scoring_references(dataset, name)
    gt = table(dataset / (name + '-gt.csv'))
    measured = {r['parameter']: float(r['value']) for r in table(dataset / 'vehicle-measured.csv')}
    vehicle = {r['parameter']: float(r['value']) for r in table(dataset / 'vehicle-reference.csv')}
    disturbance = dataset.parents[1] / 'configs' / name / (name + '-disturbance.csv')
    changes = table(disturbance) if disturbance.exists() else [dict(t=0., Cf_scale=1., Cr_scale=1., m_add_kg=0.)]
    change_times = [float(r['t']) for r in changes]
    truth = []
    for row in rows:
        t = float(row['t'])
        cond = changes[max(0, bisect_right(change_times, t+1e-9)-1)]
        mass = measured['m'] + float(cond['m_add_kg'])
        truth.append((vehicle['Cf0'] * float(cond['Cf_scale']) / mass,
                      vehicle['Cr0'] * float(cond['Cr_scale']) / mass))
    assert len(rows) == len(gt) == len(refs)
    assert all(float(r['t']) == float(g['t']) == float(f['t']) for r,g,f in zip(rows, gt, refs))
    t = np.array([float(r['t']) for r in rows]); reference = np.array(truth)
    theta = np.array([[float(r['Cf_m']), float(r['Cr_m'])] for r in rows])
    nominal = np.array(meta['initial']['theta'])
    err = 100 * (theta/reference - 1.)
    nominal_err = 100 * (nominal/reference - 1.)
    times = {float(r['t']): k for k, r in enumerate(rows)}
    force_errors, yaw_errors = [], []
    true_residuals, nominal_residuals, weighted_true, weighted_nominal = [], [], [], []
    for row in rows:
        if not row['interval_start']: continue
        i, j = times[float(row['interval_start'])], times[float(row['interval_end'])]
        force = sum(float(gt[k]['Ego lateral acceleration']) + 9.81*np.sin(float(refs[k]['bank_ref'])) for k in (i,j)) / 2
        yaw = np.radians(float(gt[j]['Ego yaw rate'])-float(gt[i]['Ego yaw rate']))/(t[j]-t[i])
        force_errors.append(float(row['specific_force_avg'])-force)
        yaw_errors.append(float(row['yaw_accel_avg'])-yaw)
        if row['updated'] == 'True':
            # Pure post-capture scoring of the frozen regressor/response pair.
            # Never call an estimator with truth or use these residuals to tune.
            phi = np.asarray(json.loads(row['force_regressor']))
            response = np.array([float(row['specific_force_avg']), float(row['yaw_accel_avg'])])
            rt, rn = response-phi@reference[j], response-phi@nominal
            noise = np.asarray(json.loads(row['noise_covariance']))
            true_residuals.append(rt); nominal_residuals.append(rn)
            weighted_true.append(float(rt@np.linalg.solve(noise,rt)))
            weighted_nominal.append(float(rn@np.linalg.solve(noise,rn)))
    windows = [('whole', 0., float('inf')), ('after10s', 10., float('inf'))]
    if event is not None: windows += [('event', event, event+6.), ('late', event+6., float('inf'))]
    metrics = []
    for window, lo, hi in windows:
        mask = (t >= lo) & (t < hi)
        selected = [r for r, keep in zip(rows, mask) if keep]
        last = np.flatnonzero(mask)[-1]
        metrics.append(dict(window=window, frames=int(mask.sum()), updates=sum(r['updated']=='True' for r in selected),
            gate_open_seconds=sum(r['gate_open']=='True' for r in selected)*.01,
            gate_open_pct=100 * sum(r['gate_open']=='True' for r in selected) / len(selected),
            reasons=dict(Counter(r['reason'] for r in selected)),
            final_ratios=theta[last].tolist(), final_truth=reference[last].tolist(),
            final_error_pct=err[last].tolist(), nominal_final_error_pct=nominal_err[last].tolist(),
            ratio_RMSE_pct=np.sqrt(np.mean(err[mask]**2,axis=0)).tolist(),
            joint_band_coverage_pct=float(100*np.mean(np.all(abs(err[mask])<=10.,axis=1))),
            final_conditional_std=[float(rows[last]['conditional_std_Cf']), float(rows[last]['conditional_std_Cr'])]))
    joint = np.all(abs(err) <= 10., axis=1)
    actual_ratio_change = len(set(tuple(r) for r in reference)) > 1
    entry = None
    if actual_ratio_change and event is not None:
        for k in np.flatnonzero(t >= event):
            if k + 100 < len(t) and joint[k:k+101].all():
                entry = dict(t=float(t[k]), confirmation_t=float(t[k+100]), wall_delay=float(t[k]-event),
                    gate_open_elapsed_s=.01*sum(r['gate_open']=='True' for r in rows if event <= float(r['t']) <= t[k]))
                break
    post_exposure = .01*sum(r['gate_open']=='True' for r in rows if event is None or float(r['t'])>=event)
    result = dict(case=name, mode=meta['mode'], metrics=metrics,
        end_ratios=theta[-1].tolist(), end_reference=reference[-1].tolist(), final_error_pct=err[-1].tolist(),
        final_both_within10pct=bool(joint[-1]), nominal_error_pct=nominal_err[-1].tolist(),
        ratio_change_present=actual_ratio_change, joint_band_entry_one_second=entry,
        convergence_10s_gate_time='not_evaluable_insufficient_exposure' if post_exposure < 10. else
            ('pass' if entry and entry['gate_open_elapsed_s']<=10. else 'fail'),
        response_score=dict(n=len(force_errors), specific_force_RMSE=float(np.sqrt(np.mean(np.square(force_errors)))) if force_errors else None,
            yaw_interval_RMSE=float(np.sqrt(np.mean(np.square(yaw_errors)))) if yaw_errors else None,
            scope='scoring only; force reference derived under the same declared bank-only projection'),
        regressor_response_diagnostic=dict(n=len(true_residuals),
            RMSE_at_true_ratios=np.sqrt(np.mean(np.square(true_residuals),axis=0)).tolist() if true_residuals else None,
            RMSE_at_nominal_ratios=np.sqrt(np.mean(np.square(nominal_residuals),axis=0)).tolist() if nominal_residuals else None,
            mean_weighted_error_at_true=float(np.mean(weighted_true)) if weighted_true else None,
            mean_weighted_error_at_nominal=float(np.mean(weighted_nominal)) if weighted_nominal else None,
            scope='pure scoring on actual-update mask, truth at interval end; no truth-conditioned rerun or mask modification'),
        parameter_truth_sources=[str(dataset/'vehicle-reference.csv'), str(disturbance) if disturbance.exists() else None],
        UI_release_in_this_trial=False, uncertainty='conditional proxy; no calibrated parameter confidence claim')
    dump(folder / 'metrics.json', result)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    frozen = freeze(args.output)
    for name, _ in CASES:
        for mode in ('integrated', 'continuous'): capture(args.output, name, mode)
    # ALL runtime captures closed before first GT/reference/config read.
    results = [score(args.output / (name+'-'+mode), name, event) for name,event in CASES for mode in ('integrated','continuous')]
    assert all(sha(ROOT/p)==h for p,h in frozen['files'].items()), 'Source changed after freeze'
    dump(args.output/'metrics.json', results)
    print(json.dumps(dict(scoring_complete=True, results=[dict(case=r['case'], mode=r['mode'],
        final_error_pct=r['final_error_pct'], within10=r['final_both_within10pct']) for r in results])), flush=True)


if __name__ == '__main__': main()
