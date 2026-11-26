"""Seal causal two-ratio fits, then calibrate and score on separate cases."""

import argparse
from collections import Counter, defaultdict, deque
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import asdict
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from capture_region import HERE, arm_path, arms, earlier, paired, prior
from fit_region import box, fit, understeer
from independent_study import lateral
from tilt_source import TiltJoin, read_tilt, stationary_measurement, tick


def replay(folder, config):
    seal = prior.read_json(folder / 'capture-seal.json')
    assert all(prior.link.sha(Path(p)) == h for p, h in seal['files'].items())
    source = Path(seal['source'])
    sensor_config = config['tilt_sensor']
    fit_config = config['fit']
    size = tick(fit_config['window_s']) + 1
    spacing = tick(fit_config['attempt_min_spacing_s'])
    active = deque(maxlen=size)
    counts = Counter()
    stages = Counter()
    last_attempt = -spacing
    with prior.estimation_guard():
        runtime = prior.read_json(source / 'runtime.json')
        nominal = prior.NominalVehicleParameters(**runtime['nominal'])
        join = TiltJoin(read_tilt(Path(seal['sensor']), sensor_config), config['static_bias'])
        rows = prior.table(source / 'trace.csv')
        with (gzip.open(source / 'packets.jsonl.gz', 'rt', encoding='utf-8') as packets,
              gzip.open(folder / 'blind-fits.jsonl.gz', 'xt', encoding='utf-8', compresslevel=3) as output):
            for frame, (line, row) in enumerate(zip(packets, rows, strict=True)):
                assert hashlib.sha256(line.encode('utf-8')).hexdigest() == row['packet_sha256']
                record = json.loads(line)
                packet, decision = record['packet'], record['decision']
                raw = packet['sample']['raw']
                identity = raw['frame_id']
                assert identity['cycle_id'] == frame and tick(raw['t']) == frame
                assert packet['clock_id'] == sensor_config['capture_clock']
                assert decision['gate_open'] == (row['gate_open'] == 'True')
                assert decision['m6_locked'] and not decision['learning_allowed']
                assert packet['estimate']['m6_locked'] and packet['estimate']['parameter_version'] == 0
                model = packet['model_evidence']
                stationary = stationary_measurement(raw, config['static_bias']['max_speed_mps'],
                                                     model['ay_sigma_mps2']**2)
                tilt, calibration, tilt_status = join.step(frame, identity['sensor_epoch'], stationary)
                b = lateral.qualified_packet(record, row, nominal)
                counts['frames'] += 1
                counts['gate_open'] += decision['gate_open']
                counts['B_qualified'] += b is not None
                counts['common_qualified'] += b is not None and tilt is not None and calibration is not None
                counts[tilt_status] += 1
                if b is None or tilt is None or calibration is None:
                    active.clear()
                else:
                    if active and b['identity'] != active[-1]['identity']:
                        active.clear()
                    assert tilt.source <= tilt.arrival <= frame <= tilt.expiry
                    speed_source = tick(raw['ego']['v']['source_t'])
                    assert speed_source <= frame
                    steer, _, yaw, _, _, ay_raw = b['values']
                    active.append(dict(frame=frame, tilt=tilt.source, tilt_expiry=tilt.expiry,
                        tilt_arrival=tilt.arrival, speed_source=speed_source, identity=b['identity'],
                        observation=(steer, tilt.gravity, yaw, ay_raw - calibration.bias, b['speed'])))
                if not decision['gate_open']:
                    stages['gate_closed'] += 1
                    continue
                assert decision['valid_until_t'] >= raw['t']
                if frame - last_attempt < spacing:
                    stages['attempt_spacing'] += 1
                    continue
                # Log a missed opportunity. Give a newly complete window its immediate gate opportunity.
                if len(active) < size:
                    reason = 'B_unqualified' if b is None else tilt_status if tilt is None else (
                        'missing_standstill_bias' if calibration is None else 'contiguous_window_incomplete')
                    stages[reason] += 1
                    continue
                last_attempt = frame
                assert active[-1]['frame'] - active[0]['frame'] + 1 == size
                stages['fit_attempt'] += 1
                quality = fit([r['observation'] for r in active], nominal, prior.PERIOD, fit_config)
                counts[quality['reason']] += 1
                stamps = dict(window_start_tick=active[0]['frame'], earliest_dynamic_source_tick=min(
                    min(r['frame'], r['tilt'], r['speed_source']) for r in active),
                    gate_expiry=decision['valid_until_t'], clock_epoch_identity=active[-1]['identity'],
                    distinct_yaw=size, distinct_speed=len({r['speed_source'] for r in active}),
                    distinct_tilt=len({r['tilt'] for r in active}), newest_tilt=active[-1]['tilt'],
                    newest_tilt_arrival=active[-1]['tilt_arrival'], newest_tilt_expiry=active[-1]['tilt_expiry'],
                    static_bias=asdict(calibration))
                output.write(json.dumps(dict(tick=frame, packet_sha256=row['packet_sha256'],
                                              support=stamps, **quality), allow_nan=False) + '\n')
    assert counts['frames'] == seal['frames']
    assert sum(stages.values()) == seal['frames']
    prior.write_json(folder / 'blind-summary.json', dict(counts=dict(counts), stages=dict(stages),
        frozen_fit_sha256=prior.link.sha(folder / 'blind-fits.jsonl.gz'),
        nominal=runtime['nominal'], calibration=asdict(join.calibration) if join.calibration else None))


def load_fit(folder):
    meta = prior.read_json(folder / 'blind-summary.json')
    raw = folder / 'blind-fits.jsonl.gz'
    assert prior.link.sha(raw) == meta['frozen_fit_sha256']
    with gzip.open(raw, 'rt', encoding='utf-8') as stream:
        return meta, [json.loads(line) for line in stream]


def characterize(folder, case, policy):
    meta, estimates = load_fit(folder)
    seal = prior.read_json(folder / 'capture-seal.json')
    measured = Path(seal['source'])
    data = Path(seal['data'])
    config_path = Path(seal['config'])
    _, _, _, base, scenario = earlier.capture_plan()
    plant = dict(scenario, seed=case['seed'], event=[case['load_at_s'], *scenario['event'][1:]])
    original = paired.score_load(measured, data, config_path, plant, policy, base['thresholds'])
    rows = prior.table(measured / 'trace.csv')
    return meta, estimates, original, rows


def calibrate(development, config):
    chunks = []
    for _, fits, original, _ in development:
        event = original['event']
        change = tick(event['t'])
        truth = np.asarray(event['after'][:2])
        clusters = defaultdict(list)
        for entry in fits:
            if entry['reason'] != 'fit' or entry['support']['earliest_dynamic_source_tick'] < change:
                continue
            normalized = abs(np.asarray(entry['theta']) - truth) / entry['scales']
            clusters[(entry['tick'] - change) // tick(config['fit']['window_s'])].append(float(max(normalized)))
        chunks.extend(dict(seed=original['seed'], index=i, n=len(values), max_error=max(values))
                      for i, values in sorted(clusters.items()))
    score = config['score']
    if len(chunks) < score['min_development_case_clusters']:
        return dict(multiplier=None, clusters=chunks, reason='insufficient_calibration')
    bound = np.quantile([r['max_error'] for r in chunks], score['development_quantile'], method='higher')
    return dict(multiplier=max(1., float(bound)), clusters=chunks, quantile=score['development_quantile'])


def estimate_error(point, reference):
    return 100 * (np.asarray(point) / np.asarray(reference) - 1)


def scoring_checkpoints(trace, fits, event, config, multiplier, nominal):
    e = tick(event['t'])
    clock = np.cumsum([(i > e and r['gate_open'] == 'True') for i, r in enumerate(trace)]) * prior.PERIOD
    rows = []
    available = []
    scoring = config['score']
    tolerance = scoring['ratio_tolerance']
    ref = np.asarray(event['after'])
    confirmations = dict(both=dict(first=None, sustained=None), all_three=dict(first=None, sustained=None))
    history = {name: (None, None) for name in confirmations}
    reasons = Counter()
    for entry in fits:
        t = entry['tick']
        assert trace[t]['gate_open'] == 'True'
        if t < e:
            continue
        time = dict(tick=t, wall_s=round((t-e)*prior.PERIOD, 8), gate_s=float(clock[t]))
        pure = entry['support']['earliest_dynamic_source_tick'] >= e
        diagnostic = dict(**time, pure=pure, reason=entry['reason'])
        if 'theta' in entry:
            theta = entry['theta']
            vector = [*theta, float(understeer(theta, nominal))]
            diagnostic.update(values=vector, error_pct=estimate_error(vector, ref).tolist())
        ok = pure and entry['reason'] == 'fit'
        if ok:
            available.append(diagnostic)
        if not pure:
            reasons['pre_event_support'] += 1
        elif entry['reason'] != 'fit':
            reasons[entry['reason']] += 1
        if ok and multiplier is not None:
            region = box(entry['theta'], entry['scales'], multiplier, tolerance, nominal)
            covered = np.all(np.asarray(region['lower']) <= ref[:2]) and np.all(ref[:2] <= np.asarray(region['upper']))
            kus_bounds = region['ku_bounds']
            kus_tolerance = scoring['kus_tolerance_exploratory']
            kus_narrow = (kus_bounds is not None and region['ku'] > 0 and
                kus_bounds[0] >= region['ku']/(1+kus_tolerance) and kus_bounds[1] <= region['ku']/(1-kus_tolerance))
            diagnostic.update(region=region, true_in_region=bool(covered), kus_narrow=bool(kus_narrow),
                confirms_both=bool(covered and region['narrow']), confirms_three=bool(
                    covered and region['narrow'] and kus_narrow and kus_bounds[0] <= ref[2] <= kus_bounds[1]))
            reasons['region_narrow' if region['narrow'] else 'region_wide'] += 1
            if region['narrow'] and not covered:
                reasons['narrow_region_misses_truth'] += 1
        for name, key in (('both', 'confirms_both'), ('all_three', 'confirms_three')):
            marks = confirmations[name]
            start, previous = history[name]
            if not diagnostic.get(key):
                history[name] = (None, None)
                continue
            if marks['first'] is None:
                marks['first'] = time
            if start is None or t - previous > tick(scoring['max_confirmation_gap_s']):
                start = t
            if marks['sustained'] is None and t - start >= tick(scoring['persistence_s']):
                marks['sustained'] = dict(time, from_wall_s=(start-e)*prior.PERIOD)
            history[name] = (start, t)
        rows.append(diagnostic)
    deadline = scoring['wall_deadline_s']
    early = [r for r in available if r['wall_s'] <= deadline]
    errors = np.asarray([r['error_pct'] for r in available])
    inside = [r for r in available if 'region' in r]
    widths = np.asarray([r['region']['relative_half_width_pct'] for r in inside])
    summary = dict(post_attempts=len(rows), pure_fit_count=len(available), pure_within_wall_deadline=len(early),
        gate_open_by_deadline_s=float(clock[min(len(clock)-1, e+tick(deadline))]), total_gate_open_s=float(clock[-1]),
        first_pure_fit_wall_s=available[0]['wall_s'] if available else None, confirmations=confirmations,
        reasons=dict(reasons), empirical_containment=float(np.mean([r['true_in_region'] for r in inside])) if inside else None,
        early_empirical_containment=float(np.mean([r['true_in_region'] for r in early])) if early and inside else None,
        point_joint_in_band_count=sum(max(abs(x) for x in r['error_pct'][:2]) <= 100*tolerance for r in available),
        early_point_joint_in_band_count=sum(max(abs(x) for x in r['error_pct'][:2]) <= 100*tolerance for r in early),
        point_rmse_pct=np.sqrt(np.mean(errors**2, axis=0)).tolist() if len(errors) else None,
        median_region_half_width_pct=np.median(widths, axis=0).tolist() if len(widths) else None,
        last_pure=available[-1] if available else None,
        last_pure_by_deadline=early[-1] if early else None)
    sustained = confirmations['both']['sustained']
    summary['meets_diagnostic_target'] = bool(sustained and sustained['wall_s'] <= deadline
        and sustained['gate_s'] <= scoring['gate_deadline_s']
        and summary['empirical_containment'] >= scoring['min_held_empirical_containment'])
    return summary, rows


def main(output):
    config = prior.read_json(HERE / 'protocol.json')
    initial = prior.read_json(output / 'capture-frozen.json')
    assert initial['protocol'] == config and initial['workspace'] == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p)) == h for p, h in initial['files'].items())
    files = [Path(__file__), HERE / 'fit_region.py', Path(lateral.__file__),
             HERE.parent / '2026-11-23-member-b-ac07-independent-tilt' / 'tilt_source.py']
    frozen = {str(p): prior.link.sha(p) for p in files}
    prior.write_json(output / 'estimation-frozen.json', dict(files=frozen, protocol=config))
    items = [(case, policy, arm_path(output, case['seed'], policy)) for case, policy in arms(config)]
    with ThreadPoolExecutor(max_workers=4) as pool:
        tasks = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
            '--output', str(output), '--folder', str(folder)], check=True): (case['seed'], policy)
            for case, policy, folder in items}
        for task in as_completed(tasks):
            task.result()
            print('Sealed causal fits', *tasks[task], flush=True)
    sealed = {str(folder):prior.link.sha(folder / 'blind-summary.json') for _, _, folder in items}
    prior.write_json(output / 'blind-seals.json', sealed)
    develop = [(c, p, f) for c, p, f in items if c['cohort'] == 'development']
    hold = [(c, p, f) for c, p, f in items if c['cohort'] == 'held_out']
    calibration_inputs = [characterize(f,c,p) for c,p,f in develop]
    calibration = calibrate(calibration_inputs, config)
    prior.write_json(output / 'development-calibration.json', calibration)
    calibration_hash = prior.link.sha(output / 'development-calibration.json')
    scored = [*calibration_inputs, *(characterize(f,c,p) for c,p,f in hold)]
    metrics = []
    for (c, p, f), (meta, fits, original, trace) in zip(develop + hold, scored, strict=True):
        n = prior.NominalVehicleParameters(**meta['nominal'])
        m, timeline = scoring_checkpoints(trace, fits, original['event'], config, calibration['multiplier'], n)
        prior.write_json(f / 'scored-regions.json', timeline)
        m.update(case=c, policy=p, capture_counts=meta['counts'], runtime_stages=meta['stages'],
            event=original['event'], ax_guard=len(prior.read_json(f / 'ax-output-guard.json')),
            standstill_calibration=meta['calibration'], baseline={key:{
                field:score[field] for field in ('final_error_pct','post_event_rmse_pct','post_event_updates',
                    'first_joint_band_without_detection','sustained_joint_band_without_detection',
                    'time_target_status','pass_ratio_event')}
                for key, score in original['methods'].items()}, trace=str(f))
        metrics.append(m)
    assert all(prior.link.sha(Path(p)) == h for p, h in frozen.items())
    assert all(prior.link.sha(Path(p) / 'blind-summary.json') == h for p, h in sealed.items())
    assert prior.link.sha(output / 'development-calibration.json') == calibration_hash
    assert initial['workspace'] == paired.workspace_snapshot()
    held_matched = [r for r in metrics if r['case']['cohort'] == 'held_out' and r['policy'] == 'fixed_iz_over_mass']
    assert len(held_matched) == 6
    prior.write_json(output / 'summary.json', dict(cases=metrics, development_calibration=calibration,
        matched_holds_confirmed=sum(r['meets_diagnostic_target'] for r in held_matched),
        total_m10_frames=sum(r['capture_counts']['frames'] for r in metrics), blind_before_reference=True,
        ui_M6_locked=True, diagnostic_updates=0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--folder', type=Path)
    args = parser.parse_args()
    if args.folder is None:
        main(args.output.resolve())
    else:
        config = prior.read_json(HERE / 'protocol.json')
        replay(args.folder.resolve(), {s:config[s] for s in ('tilt_sensor','static_bias','fit')})
