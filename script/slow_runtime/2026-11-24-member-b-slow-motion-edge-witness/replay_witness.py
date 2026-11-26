"""Run original and adjacent-node authorization on the same frozen M5 records."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_witness import (EARLY_RUN, GRID_RUN, HERE, REGIME, STRESS, configuration, paired, prior,
                             verify_sizes_and_hashes)
import confirm
from early import EarlyConfirmation
import guarded_motion
from reconstruct import reconstruct
from replay_grid import check_hashes
from run_m6 import calibration_data
from validation import load
import witness


def tasks(root, plan, m6):
    return ([('fresh', case['name'], root/case['name']) for case in plan['cases']]+
            [('previous', name, GRID_RUN/name) for name in plan['previous']]+
            [('previous_pair', name, EARLY_RUN/name) for name in plan['previous_pair']]+
            [('stress', name, STRESS/name) for name in plan['stress']]+
            [('benchmark', name, m6/name) for name in plan['controls']])


def replay(target, frames, nominal, experiment, conf, guard, calibration, limits, warmup, builder):
    with patch.object(confirm, 'Confirmation', builder):
        confirm.replay(target, frames, nominal, experiment, conf, guard, calibration, limits, warmup)


def quality_file(output, frames):
    p = output/'source-quality.csv'
    with p.open('x', encoding='utf-8', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(('t','gate_open','tilt_status','motion_qualified','validation_qualified','packet_sha256'))
        for row in frames:
            writer.writerow((row['t'], row['gate'], row['tilt_status'], 'init' in row, 'channels' in row, row['sha']))
    return p


def worker(root, index):
    plan, _, (early, original, base) = configuration()
    short, _, _, previous, stress_plan, profile, experiment, motion = base
    group, name, source = tasks(root, plan, original[1])[index]
    conf = previous['validation']
    guard = stress_plan['guard']
    calibration = calibration_data(profile)
    limits = prior.read_json(original[3])['short']['limits']
    veto = prior.read_json(REGIME/'change-calibration.json')['cutoff']
    multiplier = prior.read_json(EARLY_RUN/'early-calibration.json')['multiplier']
    destination = root/'replay'/group/name

    def builder(cfg, bound):
        return EarlyConfirmation(cfg, bound, short['short_validation_s'], veto, early['early'], multiplier)

    with prior.estimation_guard():
        n, frames = load(source, experiment, conf)
        proofs, hashes = witness.build(source, destination/'evidence', experiment, calibration, guard)
        q = quality_file(destination, frames)
        control = destination/'control'
        replay(control, frames, n, experiment, conf, guard, calibration, limits, motion['warmup_s'], builder)
        actual = destination/'adjacent'
        classifier = witness.OfferClassifier(frames, proofs)
        with (patch.object(confirm, 'offered_kind', classifier.kind),
              patch.object(guarded_motion, 'evidence', classifier.classify)):
            replay(actual, frames, n, experiment, conf, guard, calibration, limits, motion['warmup_s'], builder)
        sealed = {key: reconstruct(dest, source, n) for key, dest in (('control',control), ('adjacent',actual))}
    if group == 'previous':
        frozen = prior.read_json(GRID_RUN/'sealed-before-scoring.json')[f'fresh/{name}']['authorization']
        check_hashes(frozen['hashes'])
        assert prior.link.sha(control/'parameters.csv') == frozen['hashes'][str(GRID_RUN/'replay'/name/'parameters.csv')]
    if group in ('previous_pair', 'benchmark'):
        alias = 'fresh/'+name if group == 'previous_pair' else 'archived/'+name
        archived = EARLY_RUN/alias/'early'
        baseline = prior.read_json(EARLY_RUN/'all-predictions-sealed.json')[str(archived)]
        check_hashes(baseline['hashes'])
        assert prior.link.sha(control/'parameters.csv') == baseline['hashes'][str(archived/'parameters.csv')]
    hashes[str(q)] = prior.link.sha(q)
    prior.write_json(destination/'item-sealed.json', dict(**sealed, evidence={'hashes':hashes}))


def run(root):
    plan, _, (_, initial, _) = configuration()
    capture = prior.read_json(root/'capture-frozen.json')
    snapshot = paired.workspace_snapshot()
    assert capture['protocol'] == plan and capture['workspace'] == snapshot
    files = dict(capture['files'])
    files.update({str(p): prior.link.sha(p) for p in (Path(__file__), Path(witness.__file__))})
    check_hashes(files)
    assert capture['source_seals'] == verify_sizes_and_hashes(root, [c['name'] for c in plan['cases']])
    assert prior.read_json(GRID_RUN/'capture-frozen.json')['source_seals'] == verify_sizes_and_hashes(
        GRID_RUN, plan['previous'])
    old = prior.read_json(EARLY_RUN/'capture-frozen.json')['source_seals']
    assert verify_sizes_and_hashes(EARLY_RUN, plan['previous_pair']) == {name:old[name] for name in plan['previous_pair']}
    controls = prior.read_json(STRESS/'all-estimates-sealed.json')
    assert verify_sizes_and_hashes(STRESS, plan['stress']) == {name:controls[name] for name in plan['stress']}
    original, m6, _, _ = initial
    assert all(name in original['cases'] for name in plan['controls'])
    frozen_m6 = prior.read_json(m6/'all-estimates-sealed.json')
    for name in plan['controls']:
        assert prior.read_json(m6/name/'m6-isolated'/'sealed.json') == frozen_m6[str(m6/name)]['point']
    prior.write_json(root/'replay-frozen.json', dict(files=files, workspace=snapshot, protocol=plan))
    actions = tasks(root, plan, m6)
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                '--output', str(root), '--index', str(i)], check=True): (group,name)
                for i,(group,name,_) in enumerate(actions)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed both replays', *jobs[job], flush=True)
    seals = {f'{group}/{name}': prior.read_json(root/'replay'/group/name/'item-sealed.json') for group,name,_ in actions}
    for item in seals.values():
        for branch in item.values():
            check_hashes(branch['hashes'])
    check_hashes(files)
    assert paired.workspace_snapshot() == snapshot
    prior.write_json(root/'sealed-before-scoring.json', seals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--index', type=int)
    args = parser.parse_args()
    if args.index is None:
        run(args.output.resolve())
    else:
        worker(args.output.resolve(), args.index)
