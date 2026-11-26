"""Freeze the early-look margin and seal matched fixed and sequential replays."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_sequential import ANCHOR, HERE, configuration, paired, prior, verify_sizes_and_hashes
import guarded_motion
import hold_replay
from reconstruct import reconstruct
from replay_grid import check_hashes
from replay_motion import tick
from run_hold import prepare_base, settings, tasks as prior_tasks
from sequential import SequentialHold, learn
from validation import load
import witness


def tasks(root, plan, old, edge, m6):
    fresh = [('fresh',case['name'],root/case['name'],None) for case in plan['cases']]
    archive = [('last_fresh' if group=='fresh' else group,name,source,f'{group}/{name}')
               for group,name,source,_ in prior_tasks(ANCHOR,old,edge,m6)]
    return fresh+archive


def development(base, config, hold, short, fixed):
    _, longer, stress, longer_plan, stress_plan, *_ = base
    examples = []
    paths = [('641107',stress/'interior-clean',stress_plan['load_at_s']),
             ('681107',longer/'fresh-clean',longer_plan['load_at_s'])]
    with prior.estimation_guard():
        for seed, source, event in paths:
            nominal, frames = load(source, config.experiment, config.conf)
            drafts, decisions = hold_replay.read_drafts(ANCHOR/'development'/seed/'control', frames)
            examples.append((seed,nominal,frames,drafts,decisions,tick(event)))
        return learn(examples,short,fixed['selected'],config.experiment['fit'],hold['max_wall_s'])


def worker(root,index):
    plan,(old,edge,_,(early,original,base)) = configuration()
    s = settings(early,original,base)
    group,name,source,archive = tasks(root,plan,old,edge,original[1])[index]
    output = root/'replay'/group/name
    fixed = prior.read_json(ANCHOR/'transition-calibration.json')
    terminal = prior.read_json(root/'sequential-calibration.json')
    with prior.estimation_guard():
        n,frames = load(source,s.experiment,s.conf)
        if archive is None:
            drafts, upstream, proof, inputs = prepare_base(output, source, n, frames, s)
        else:
            frozen = prior.read_json(ANCHOR/'sealed-before-scoring.json')[archive]
            baseline = frozen['hold']
            upstream = frozen['control']
            drafts = Path(frozen['control_path'])
            comparison = ANCHOR/'replay'/archive/'hold'
            inputs = frozen['inputs']['hashes']
            check_hashes(inputs)
            check_hashes(upstream['hashes'])
            check_hashes(baseline['hashes'])
            file, = [Path(p) for p in inputs if Path(p).name=='edge-proof.json']
            proof = prior.read_json(file)['proofs']
        classifier = witness.OfferClassifier(frames,proof)

        def predict(target):
            trace = hold_replay.replay(target,source,drafts,frames,n,old['hold'],fixed,s.conf,s.guard,s.calibration,
                                       s.experiment['fit'],s.warm)
            result = reconstruct(target,source,n)
            result['hashes'].update(trace)
            return result

        with patch.object(guarded_motion,'evidence',classifier.classify):
            if archive is None:
                comparison = output/'fixed'
                baseline = predict(comparison)

            def build(cfg, law, expiry):
                return SequentialHold(cfg,law,expiry,plan['sequential'],terminal)

            with patch.object(hold_replay,'TransitionHold',build):
                varied = predict(output/'sequential')
    capture = prior.read_json(source/'capture-seal.json')
    prior.write_json(output/'item-sealed.json',dict(fixed=baseline,fixed_path=str(comparison),drafts=upstream,
        drafts_path=str(drafts),sequential=varied,inputs={'hashes':dict(inputs,**capture['files'])}))


def run(root):
    plan,(old,edge,_,(early,original,base)) = configuration()
    s = settings(early,original,base)
    snapshot = paired.workspace_snapshot()
    captured = prior.read_json(root/'capture-frozen.json')
    assert captured['protocol']==plan and captured['workspace']==snapshot
    stamp = dict(captured['files'])
    stamp.update({str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'sequential.py')})
    check_hashes(stamp)
    assert captured['source_seals']==verify_sizes_and_hashes(root,[c['name'] for c in plan['cases']])
    original_rule = prior.read_json(ANCHOR/'transition-calibration.json')
    learned = development(base,s,old['hold'],plan['sequential'],original_rule)
    path = root/'sequential-calibration.json'
    prior.write_json(path,learned)
    stamp[str(path)] = prior.link.sha(path)
    prior.write_json(root/'replay-frozen.json',dict(protocol=plan,files=stamp,workspace=snapshot))
    print('Frozen margin',learned['margin'],'blocks',len(learned['blocks']),flush=True)
    work = tasks(root,plan,old,edge,original[1])
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                        '--output',str(root),'--index',str(i)],check=True):(g,name) for i,(g,name,_,_) in enumerate(work)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed',*jobs[job],flush=True)
    seals = {f'{g}/{name}':prior.read_json(root/'replay'/g/name/'item-sealed.json') for g,name,_,_ in work}
    for item in seals.values():
        for label in ('fixed','drafts','sequential','inputs'):
            check_hashes(item[label]['hashes'])
    check_hashes(stamp)
    assert paired.workspace_snapshot()==snapshot
    prior.write_json(root/'sealed-before-scoring.json',seals)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--index',type=int)
    args=parser.parse_args()
    if args.index is None:
        run(args.output.resolve())
    else:
        worker(args.output.resolve(),args.index)
