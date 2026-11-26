"""Calibrate and seal a separate post-confirmation delay over archived and fresh inputs."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch

from capture_hold import ANCHOR, EARLY_RUN, HERE, REGIME, configuration, paired, prior, verify_sizes_and_hashes
import confirm
from early import EarlyConfirmation
import guarded_motion
import hold_replay
from reconstruct import reconstruct
from replay_grid import check_hashes
from replay_motion import tick
from replay_witness import replay as replay_base, tasks as edge_tasks
from run_m6 import calibration_data
from transition import calibrate
from validation import load
import witness


def tasks(root, plan, previous, m6):
    fresh = [('fresh',case['name'],root/case['name'],None) for case in plan['cases']]
    archive = [('prior_fresh' if group == 'fresh' else group, name, source, f'{group}/{name}')
               for group,name,source in edge_tasks(ANCHOR, previous, m6)]
    return fresh+archive


def settings(early, original, base):
    short, _, _, previous, stress, profile, experiment, motion = base
    return SimpleNamespace(experiment=experiment, conf=previous['validation'], guard=stress['guard'],
        calibration=calibration_data(profile), limits=prior.read_json(original[3])['short']['limits'],
        veto=prior.read_json(REGIME/'change-calibration.json')['cutoff'], duration=short['short_validation_s'],
        multiplier=prior.read_json(EARLY_RUN/'early-calibration.json')['multiplier'], warm=motion['warmup_s'],
        early=early['early'])


def prepare_base(output, source, n, frames, s):
    proofs, inputs = witness.build(source, output/'evidence', s.experiment, s.calibration, s.guard)
    classifier = witness.OfferClassifier(frames, proofs)

    def builder(cfg, bound):
        return EarlyConfirmation(cfg, bound, s.duration, s.veto, s.early, s.multiplier)

    control = output/'control'
    with (patch.object(confirm, 'offered_kind', classifier.kind),
          patch.object(guarded_motion, 'evidence', classifier.classify)):
        replay_base(control, frames, n, s.experiment, s.conf, s.guard, s.calibration, s.limits, s.warm, builder)
    seal = reconstruct(control, source, n)
    inputs[str(control/'sealed.json')] = prior.link.sha(control/'sealed.json')
    return control, seal, proofs, inputs


def development(root, base, s, rules):
    _, old_run, stress, previous_plan, stress_plan, *_ = base
    context = []
    extra = {}
    entries = [('641107', stress/'interior-clean', stress_plan['load_at_s']),
               ('681107', old_run/'fresh-clean', previous_plan['load_at_s'])]
    with prior.estimation_guard():
        for name, source, event in entries:
            assert source.name in ('interior-clean','fresh-clean')
            n, frames = load(source, s.experiment, s.conf)
            directory = root/'development'/name
            control, seal, _, captured = prepare_base(directory, source, n, frames, s)
            extra.update(captured)
            extra.update(seal['hashes'])
            drafts, history = hold_replay.read_drafts(control, frames)
            context.append((name,n,frames,drafts,history,tick(event)))
        result = calibrate(context, rules, s.limits, s.experiment['fit'])
    return result, extra


def worker(root, index):
    plan, previous, _, (early, original, base) = configuration()
    s = settings(early, original, base)
    group,name,source,archive = tasks(root, plan, previous, original[1])[index]
    output = root/'replay'/group/name
    rule = prior.read_json(root/'transition-calibration.json')
    with prior.estimation_guard():
        n, frames = load(source, s.experiment, s.conf)
        if archive is None:
            control, baseline, proofs, sources = prepare_base(output, source, n, frames, s)
        else:
            directory = ANCHOR/'replay'/archive
            frozen = prior.read_json(ANCHOR/'sealed-before-scoring.json')[archive]
            baseline = frozen['adjacent']
            sources = frozen['evidence']['hashes']
            check_hashes(sources)
            check_hashes(baseline['hashes'])
            control = directory/'adjacent'
            proofs = prior.read_json(directory/'evidence'/'edge-proof.json')['proofs']
        candidate = output/'hold'
        classifier = witness.OfferClassifier(frames, proofs)
        with patch.object(guarded_motion, 'evidence', classifier.classify):
            hashes = hold_replay.replay(candidate, source, control, frames, n, plan['hold'], rule, s.conf,
                                       s.guard, s.calibration, s.experiment['fit'], s.warm)
        seal = reconstruct(candidate, source, n)
        seal['hashes'].update(hashes)
    capture = prior.read_json(source/'capture-seal.json')
    quality = {p:h for p,h in capture['files'].items()}
    prior.write_json(output/'item-sealed.json', dict(control=baseline, control_path=str(control), hold=seal,
                     inputs={'hashes':dict(sources,**quality)}))


def run(root):
    plan, previous, _, (early, original, base) = configuration()
    snapshot = paired.workspace_snapshot()
    capture = prior.read_json(root/'capture-frozen.json')
    assert capture['protocol'] == plan and capture['workspace'] == snapshot
    files = dict(capture['files'])
    files.update({str(p):prior.link.sha(p) for p in (Path(__file__), HERE/'transition.py', HERE/'hold_replay.py')})
    check_hashes(files)
    assert capture['source_seals'] == verify_sizes_and_hashes(root, [case['name'] for case in plan['cases']])
    rules, evidence = development(root, base, settings(early, original, base), plan['hold'])
    check_hashes(evidence)
    rule_file = root/'transition-calibration.json'
    prior.write_json(rule_file, rules)
    files.update(evidence)
    files[str(rule_file)] = prior.link.sha(rule_file)
    prior.write_json(root/'replay-frozen.json', dict(protocol=plan, workspace=snapshot, files=files))
    print('Frozen development rule', rules['selected'], flush=True)
    work = tasks(root, plan, previous, original[1])
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                        '--output',str(root),'--index',str(i)],check=True): (g,name) for i,(g,name,_,_) in enumerate(work)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed', *jobs[job], flush=True)
    seals = {f'{g}/{name}':prior.read_json(root/'replay'/g/name/'item-sealed.json') for g,name,_,_ in work}
    for item in seals.values():
        for branch in ('hold','control','inputs'):
            check_hashes(item[branch]['hashes'])
    check_hashes(files)
    assert snapshot == paired.workspace_snapshot()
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
