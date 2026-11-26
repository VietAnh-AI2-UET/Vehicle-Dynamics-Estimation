"""Seal traces for the first-marker policy and the two inherited comparisons."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_marker_hold_batch import ARCHIVED, HERE, PROTOCOL, plan, prior
import run_marker_study as parent
from run_marker_study import CALIBRATION, ac06_plan, raw_evidence, replay, run_force, settings
from hold_first import HoldFirst


POLICIES = ('force', 'raw-150', 'hold-first')


def inputs(root, group):
    config = plan()
    _, development = parent.inventory(ARCHIVED, 'development')
    archived_plan, verification = parent.inventory(ARCHIVED, 'verification')
    sources = {}
    group_key = 'development' if group == 'development' else 'verification_archive'
    for case in config[group_key]:
        old_group, source = ('verification', verification[case]) if case in verification else (
            'development', development[case])
        sources[case] = (source, old_group)
    if group == 'verification':
        capture = prior.read_json(root / 'capture' / 'sealed.json')
        assert capture['protocol_sha256'] == prior.link.sha(PROTOCOL)
        assert capture['script_sha256'] == prior.link.sha(HERE / 'capture_marker_hold_batch.py')
        for spec in config['fresh']:
            case = spec['name']
            source = root / 'capture' / case
            assert capture['source_hashes'][case] == prior.link.sha(source / 'capture-seal.json')
            sources[case] = (source, None)
    return archived_plan['raw_marker'], sources


def fingerprints():
    files = (PROTOCOL, Path(__file__), HERE / 'hold_first.py', HERE / 'capture_marker_hold_batch.py')
    return dict(parent.code_hashes(), **{str(path): prior.link.sha(path) for path in files})


def run_hold_branch(output, *args):
    repeats = []
    with patch.object(parent, 'MarkedForceLearner', partial(HoldFirst, repeat_log=repeats.append)):
        result = parent.marked_branch(output, *args)
    path = output / 'suppressed-markers.json'
    prior.write_json(path, repeats)
    result['hashes'][str(path)] = prior.link.sha(path)
    return result


def worker(root, group, case):
    detector, sources = inputs(root, group)
    source, old_group = sources[case]
    source_hash = prior.link.sha(source / 'capture-seal.json')
    flags, rules, options, variant = settings()
    threshold = ac06_plan()['force_threshold_mps2']
    out = root / group / case
    trials = {}
    if old_group:
        old_root = ARCHIVED / old_group / case
        old = prior.read_json(ARCHIVED / (old_group + '-seal.json'))
        assert old['implementation'] == parent.code_hashes()
        seal = prior.read_json(old_root / 'case-seal.json')
        assert seal == old['cases'][case] and seal['source_sha256'] == source_hash
        assert seal['M3_updates'] == 0 and seal['UI_M6_locked']
        for policy in POLICIES[:2]:
            record = seal['variants'][policy]
            replay.check_hashes(record['hashes'])
            trials[policy] = dict(trace=str(old_root / policy), record=record)

    with prior.estimation_guard():
        nominal, rows = replay.collect(source, options)
        prepared = replay.windows(rows, nominal, rules, replay.tick(variant['window_s']), True)
        scales = prior.read_json(CALIBRATION)['selected']['limits']
        evidence = raw_evidence(rows, nominal, options, rules, detector, scales)
        args = (rows, nominal, variant, rules, prepared, options, flags, threshold)
        for policy in POLICIES:
            if policy in trials:
                continue
            trace = out / policy
            if policy == 'force':
                record = run_force(trace, *args)
            else:
                execute = run_hold_branch if policy == 'hold-first' else parent.marked_branch
                record = execute(trace, *args, 'raw-150', detector, evidence)
            trials[policy] = dict(trace=str(trace), record=record)
            print('Sealed', group, case, policy, record['updates'], flush=True)
    prior.write_json(out / 'case-seal.json', dict(
        source_sha256=source_hash, variants=trials, M3_updates=0, UI_M6_locked=True))


def run(root, group):
    _, sources = inputs(root, group)
    freeze = fingerprints()
    if group == 'verification':
        assert prior.read_json(root / 'development-seal.json')['implementation'] == freeze
    (root / group).mkdir(parents=True, exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
                 '--root', str(root), '--group', group, '--case', case], check=True) for case in sources]
        for job in jobs:
            job.result()
    assert freeze == fingerprints()
    prior.write_json(root / (group + '-seal.json'), dict(implementation=freeze, cases={
        case: prior.read_json(root / group / case / 'case-seal.json') for case in sources}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--group', choices=('development', 'verification'), required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    if args.case:
        worker(args.root.resolve(), args.group, args.case)
    else:
        run(args.root.resolve(), args.group)
