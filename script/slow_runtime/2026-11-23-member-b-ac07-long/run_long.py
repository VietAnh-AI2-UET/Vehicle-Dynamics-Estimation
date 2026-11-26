"""Extend the previous AC-07 excitation without changing the learners or gates."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
from dataclasses import replace
import importlib.util
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
JOINT = HERE.parent / '2026-11-23-member-b-ac07-disjoint'
spec = importlib.util.spec_from_file_location('ac07_disjoint', JOINT / 'run_study.py')
joint = importlib.util.module_from_spec(spec)
spec.loader.exec_module(joint)
prior, paired = joint.prior, joint.paired


def duration_bound_driver(original, reference_duration):
    # M10 sizes its original chirp using the scenario duration. Keep its phase
    # and speed command identical while extending the actual simulation.
    def driver(config, vehicle, state):
        return original(replace(config, duration_s=reference_duration), vehicle, state)
    return driver


def capture_arm(output, case, policy, base_protocol, maneuver, group_protocol, reference_duration):
    folder = output / f'seed-{case["seed"]}' / policy
    fixed_driver = duration_bound_driver(prior.m10.driver_input, reference_duration)
    with patch.object(prior.m10, 'driver_input', fixed_driver):
        config, data, original = joint.generate(folder, case, base_protocol, maneuver, policy)
    estimate = folder / 'joint'
    joint.replay(estimate, original, group_protocol)
    return config, data, original, estimate


def load_plan():
    cfg = prior.read_json(HERE / 'protocol.json')
    group_path = (HERE / cfg['source_joint_protocol']).resolve()
    maneuver_path = (HERE / cfg['source_maneuver_protocol']).resolve()
    group_protocol = prior.read_json(group_path)
    maneuver = prior.read_json(maneuver_path)['maneuvers']['multisine']
    base_protocol = prior.read_json(paired.PREVIOUS / 'protocol.json')
    case = next(x for x in base_protocol['cases'] if x['name'] == group_protocol['case'])
    return cfg, group_path, maneuver_path, group_protocol, maneuver, base_protocol, case


def arm_completion(output, seed, policy):
    return output / f'seed-{seed}' / policy / 'completed-capture.json'


def arm_process(output, seed, policy):
    cfg, _, _, group_protocol, maneuver, base_protocol, case = load_plan()
    assert seed in cfg['seeds'] and policy in group_protocol['plant_policies']
    record = capture_arm(output, dict(case, seed=seed, duration_s=cfg['duration_s']), policy,
                         base_protocol, maneuver, group_protocol, cfg['reference_steering_duration_s'])
    prior.write_json(arm_completion(output, seed, policy), dict(paths=list(map(str, record))))


def capture_child(output, seed, policy):
    # Use isolated interpreters with inherited standard streams. Windows
    # multiprocessing requires interprocess named pipes in this environment.
    subprocess.run([sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                    '--output', str(output), '--arm-seed', str(seed), '--arm-policy', policy], check=True)
    return tuple(Path(x) for x in prior.read_json(arm_completion(output, seed, policy))['paths'])


def verify_command_prefix(data, archived, duration):
    name = data.name
    command = 'Steering robot command'
    current = [(r['t'], r[command]) for r in prior.table(data / (name + '-gt.csv')) if float(r['t']) <= duration]
    reference = [(r['t'], r[command]) for r in prior.table(archived / (name + '-gt.csv'))]
    assert current == reference
    return len(reference)


def at_exposure(rows, event, target_s):
    indices = [i for i, r in enumerate(rows) if float(r['t']) > event and r['gate_open'] == 'True']
    enough = len(indices) >= round(target_s / prior.PERIOD)
    checkpoint = indices[round(target_s / prior.PERIOD) - 1] if enough else None
    return len(indices) * prior.PERIOD, checkpoint


def group_exposure(rows, groups, event, limit, min_gate, thresholds):
    t = event['t']
    gate_open, position = at_exposure(rows, t, min_gate)
    checkpoint_s = float(rows[position]['t']) if position is not None else None
    post = [r for r in rows if float(r['t']) >= t]
    cutoff = [r for r in post if checkpoint_s is not None and float(r['t']) <= checkpoint_s]
    reference = np.asarray(event['after'])
    methods = {}
    for method in ('rls', 'integral', 'pair', 'triple'):
        def checkpoint_stats(sequence):
            params = np.array([[float(r[f'{method}_{key}']) for key in ('Cf_m', 'Cr_m', 'K_us')] for r in sequence])
            errors = 100 * (params / reference - 1)
            good = abs(errors) <= [thresholds['ratio_band_pct'], thresholds['ratio_band_pct'],
                                   thresholds['ku_band_pct_exploratory']]
            return dict(end_error_pct=errors[-1].tolist(), rmse_pct=np.sqrt(np.mean(errors**2, axis=0)).tolist(),
                        joint_ratio_coverage_pct=float(100 * np.mean(np.all(good[:, :2], axis=1))),
                        required_band_coverage_pct=float(100 * np.mean(np.all(good, axis=1))),
                        updates=sum(r[f'{method}_updated'] == 'True' for r in sequence))
        methods[method] = None if not cutoff else checkpoint_stats(cutoff)
    candidates = [g for g in groups if g['method'] == 'triple' and g['windows'][0][0] >= t]
    spans = [g['windows'][-1][1] - g['windows'][0][0] for g in candidates]
    if spans:
        assert max(spans) <= limit + 1e-9
    first = candidates[0] if candidates else None
    accepted = [g for g in candidates if g['reason'] == 'updated']
    return dict(gate_open_s=gate_open, gate_exposure_reached=checkpoint_s is not None,
                first_target_exposure_at_t=checkpoint_s,
                first_target_exposure_at_wall_s=None if checkpoint_s is None else checkpoint_s - t,
                triple_post_candidates=len(candidates), triple_post_accepted=len(accepted),
                triple_post_candidates_before_or_at_target_exposure=None if checkpoint_s is None else
                    sum(g['t'] <= checkpoint_s for g in candidates),
                triple_post_accepted_before_or_at_target_exposure=None if checkpoint_s is None else
                    sum(g['t'] <= checkpoint_s for g in accepted),
                triple_first_candidate_at_wall_s=None if first is None else first['t'] - t,
                triple_first_accepted_at_wall_s=None if not accepted else accepted[0]['t'] - t,
                triple_span_s=None if not spans else [min(spans), max(spans)],
                acquisition_target_met=checkpoint_s is not None and bool(candidates),
                at_gate_exposure=methods)


def check_regressions(output, group_protocol, base_protocol):
    earlier_joint = JOINT / 'run-verified-02'
    earlier_source = joint.BASIS / 'run-verified-03/regression'
    baseline = {r['name']: r for r in prior.read_json(earlier_joint / 'summary.json')['regression']}
    validate = []
    for case in base_protocol['cases']:
        name = case['name']
        if name not in group_protocol['regression_cases']:
            continue
        target = output / 'regression' / name / 'joint'
        source = earlier_source / name
        print(f'Replay unchanged control {name}', flush=True)
        joint.replay(target, source, group_protocol)
        original_score = prior.read_json(source / 'metrics.json')
        if 'straight' in original_score:
            gt = paired.PREVIOUS_RUN / 'datasets' / name / (name + '-gt.csv')
            result = joint.score_straight(target, original_score, gt, case, base_protocol['thresholds'])
            assert result['straight'] == baseline[name]['straight']
            verdict = result['straight']['passes']
        else:
            result = joint.score_event(target, original_score, source, base_protocol['thresholds'])
            assert result['methods'] == baseline[name]['methods']
            verdict = {method: score['pass_ratio_event'] for method, score in result['methods'].items()}
        assert prior.link.sha(Path(result['trace'])) == prior.link.sha(Path(baseline[name]['trace']))
        validate.append(dict(name=name, exact_trace_parity=True, exact_score_parity=True, verdict=verdict, **result))
    return validate


def write_readout(output, runs):
    with (output / 'exposure.csv').open('x', encoding='utf-8', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('seed', 'policy', 'gate_open_s', 'wall_to_10_s_of_gate', 'triple_candidates',
                         'triple_accepted', 'triple_accepted_by_10_s', 'method', 'error_at_10_s_gate_Cf_pct',
                         'error_at_10_s_gate_Cr_pct', 'error_at_10_s_gate_K_us_pct', 'final_Cf_pct', 'final_Cr_pct',
                         'final_K_us_pct', 'pass'))
        for run in runs:
            exposure = run['exposure']
            for method, metric in run['methods'].items():
                checkpoint = exposure['at_gate_exposure'][method]
                writer.writerow((run['seed'], run['policy'], exposure['gate_open_s'],
                                 exposure['first_target_exposure_at_wall_s'], exposure['triple_post_candidates'],
                                 exposure['triple_post_accepted'], exposure['triple_post_accepted_before_or_at_target_exposure'],
                                 method, *([None]*3 if checkpoint is None else checkpoint['end_error_pct']),
                                 *metric['final_error_pct'], metric['pass_ratio_event']))


def main(output, worker_count=None):
    output.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    cfg, group_path, maneuver_path, group_protocol, maneuver, base_protocol, case = load_plan()
    thresholds = base_protocol['thresholds']
    config_paths = [HERE / 'protocol.json', Path(__file__), group_path, maneuver_path, JOINT / 'run_study.py',
                    joint.BASIS / 'study.py', paired.PREVIOUS / 'replay.py', paired.PREVIOUS / 'protocol.json',
                    prior.RESEARCH / 'vde/yaw_integral_m6.py']
    config_paths.extend(sorted((prior.ROOT / 'script/sim').glob('*.py')))
    for scope in group_protocol['regression_cases']:
        source = joint.BASIS / 'run-verified-03/regression' / scope
        config_paths.extend(source / name for name in ('trace.csv', 'runtime.json', 'integral-fits.jsonl.gz', 'packets.jsonl.gz'))
    hashes = {str(path): prior.link.sha(path) for path in config_paths}
    prior.write_json(output / 'frozen.json', dict(protocol=cfg, group_protocol=group_protocol, maneuver=maneuver,
                                                  cases=case, file_hashes=hashes))

    requested = [(seed, policy) for seed in cfg['seeds'] for policy in group_protocol['plant_policies']]
    estimates = {}
    with ThreadPoolExecutor(max_workers=worker_count or cfg['run_workers']) as executor:
        futures = {executor.submit(capture_child, output, seed, policy): (seed, policy)
                   for seed, policy in requested}
        for future in as_completed(futures):
            key = futures[future]
            estimates[key] = future.result()
            print(f'Sealed capture and estimate {key[0]} {key[1]}', flush=True)

    # Every AC-07 capture and joint trace is now closed before truth scoring.
    comparison, scored, pairs = {}, [], []
    archived = JOINT / 'run-verified-02/seed-281107/fixed_iz/datasets' / case['name']
    for seed, policy in requested:
        config, data, original, estimate = estimates[seed, policy]
        score = paired.score_load(original, data, config, dict(case, seed=seed), policy, thresholds)
        comparison[seed, policy] = score
        original_prefix = verify_command_prefix(data, archived, cfg['reference_steering_duration_s'])
        result = joint.score_event(estimate, score, original, thresholds)
        rows, groups = joint.load_group_trace(estimate)
        exposure = group_exposure(rows, groups, score['event'], group_protocol['history_max_s'],
                                  cfg['target_post_event_gate_open_s'], thresholds)
        scored.append(dict(seed=seed, policy=policy, name=case['name'], data=str(data), source=str(original),
                           original_steering_prefix_frames=original_prefix, exposure=exposure, **result))
    for seed in cfg['seeds']:
        pairs.append(paired.compare_pair(*(comparison[seed, p] for p in group_protocol['plant_policies']), case['name']))
    regressions = check_regressions(output, group_protocol, base_protocol)
    assert all(prior.link.sha(Path(path)) == digest for path, digest in hashes.items())
    assert snapshot == paired.workspace_snapshot()
    prior.write_json(output / 'summary.json', dict(fresh=scored, pairs=pairs, regression=regressions,
        locked_ui=True, no_M3_feedback=True, all_long_traces_sealed_before_scoring=True))
    write_readout(output, scored)
    joint.write_table(output, scored, regressions)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--workers', type=int)
    parser.add_argument('--arm-seed', type=int)
    parser.add_argument('--arm-policy')
    args = parser.parse_args()
    if args.arm_seed is None and args.arm_policy is None:
        main(args.output.resolve(), args.workers)
    else:
        arm_process(args.output.resolve(), args.arm_seed, args.arm_policy)
