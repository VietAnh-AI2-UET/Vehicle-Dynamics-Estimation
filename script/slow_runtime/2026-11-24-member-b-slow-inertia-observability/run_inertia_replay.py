"""Replay joint and profile-confirmed parameter publications and seal every trace."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_inertia_holdout import ARCHIVE, HERE, OLD, PROTOCOL, plan, prior
from run_marker_study import CALIBRATION, ac06_plan, raw_evidence, replay, settings
from inertia_witness import InertiaWitnessLearner


def load_previous_module(name, filename):
    spec = spec_from_file_location(name, OLD / filename)
    module = module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


old_runner = load_previous_module('first_marker_runner', 'run_hold.py')


def inputs(root, group):
    protocol = plan()
    old_dev = old_runner.inputs(ARCHIVE, 'development')
    old_verify = old_runner.inputs(ARCHIVE, 'verification')
    archived = {'development': old_dev[1], 'verification': old_verify[1]}
    selections = (protocol['development'] if group == 'development' else
                  [('verification', key) for key in protocol['regressions']])
    cases = {case: (archived[stage][case][0], stage) for stage, case in selections}
    if group == 'verification':
        captured = prior.read_json(root / 'capture' / 'capture-sealed.json')
        assert captured['protocol_sha256'] == prior.link.sha(PROTOCOL)
        assert captured['script_sha256'] == prior.link.sha(HERE / 'capture_inertia_holdout.py')
        for spec in protocol['fresh']:
            case = spec['name']
            source = root / 'capture' / case
            assert captured['captures'][case] == prior.link.sha(source / 'capture-seal.json')
            cases[case] = (source, None)
    return old_dev[0], cases


def fingerprints():
    files = (PROTOCOL, Path(__file__), HERE / 'inertia_witness.py', HERE / 'capture_inertia_holdout.py',
             OLD / 'run_hold.py', OLD / 'hold_first.py')
    return dict(old_runner.fingerprints(), **{str(path): prior.link.sha(path) for path in files})


def methods(root, group):
    if group == 'development':
        return plan()['methods']
    lock = prior.read_json(root / 'locked-method.json')
    assert lock['implementation'] == fingerprints()
    assert lock['development_sha256'] == prior.link.sha(root / 'development-seal.json')
    return list(dict.fromkeys(('joint', lock['method'])))


def branch(target, mode, args, weights):
    if mode == 'joint':
        return old_runner.run_hold_branch(target, *args)
    log = []
    subtype = partial(InertiaWitnessLearner, review_mode=mode, weights=weights, comparison_log=log.append)
    with patch.object(old_runner, 'HoldFirst', subtype):
        result = old_runner.run_hold_branch(target, *args)
    ledger = target / 'inertia-witnesses.json'
    prior.write_json(ledger, log)
    result['hashes'][str(ledger)] = prior.link.sha(ledger)
    return result


def worker(root, group, case):
    detector, sources = inputs(root, group)
    source, old_group = sources[case]
    source_sha = prior.link.sha(source / 'capture-seal.json')
    flags, rules, options, variant = settings()
    threshold = ac06_plan()['force_threshold_mps2']
    out = root / group / case
    desired = methods(root, group)
    trials = {}
    if old_group:
        old_seal = prior.read_json(ARCHIVE / (old_group + '-seal.json'))
        assert old_seal['implementation'] == old_runner.fingerprints()
        old = old_seal['cases'][case]
        assert old['source_sha256'] == source_sha and old['M3_updates'] == 0 and old['UI_M6_locked']
        trials['joint'] = old['variants']['hold-first']
        replay.check_hashes(trials['joint']['record']['hashes'])
    if any(mode not in trials for mode in desired):
        with prior.estimation_guard():
            nominal, rows = replay.collect(source, options)
            prepared = replay.windows(rows, nominal, rules, replay.tick(variant['window_s']), True)
            scales = prior.read_json(CALIBRATION)['selected']['limits']
            evidence = raw_evidence(rows, nominal, options, rules, detector, scales)
            args = (rows, nominal, variant, rules, prepared, options, flags, threshold, 'raw-150', detector, evidence)
            for mode in desired:
                if mode not in trials:
                    target = out / mode
                    record = branch(target, mode, args, plan()['weights_from_held_to_joint'])
                    trials[mode] = dict(trace=str(target), record=record)
                    print('Sealed', group, case, mode, record['updates'], flush=True)
    prior.write_json(out / 'case-seal.json', dict(
        source_sha256=source_sha, variants=trials, UI_M6_locked=True, M3_updates=0))


def run(root, group):
    _, sources = inputs(root, group)
    methods(root, group)
    code = fingerprints()
    (root / group).mkdir(parents=True, exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
                 '--root', str(root), '--group', group, '--case', case], check=True) for case in sources]
        for job in jobs:
            job.result()
    assert fingerprints() == code
    prior.write_json(root / (group + '-seal.json'), dict(implementation=code, cases={
        case: prior.read_json(root / group / case / 'case-seal.json') for case in sources},
        method_sha256=prior.link.sha(root / 'locked-method.json') if group == 'verification' else None))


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
