"""Freeze the between-fit cadence on development records, then replay blind."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_between import ARCHIVE, HERE, TRANSITION, configuration, paired, prior, verify_sizes_and_hashes
from between import BetweenFitsHold, choose, stream
import guarded_motion
import hold_replay
from reconstruct import reconstruct
from replay_grid import check_hashes
from replay_motion import tick
from run_hold import prepare_base, settings
from run_sequential import tasks as previous_tasks
from sequential import SequentialHold
from validation import load
import witness


def tasks(root,plan,previous,hold,edge,m6):
    fresh = [('fresh',r['name'],root/r['name'],None) for r in plan['cases']]
    archives = [('last_pair' if g=='fresh' else g,n,s,f'{g}/{n}') for g,n,s,_ in
                previous_tasks(ARCHIVE,previous,hold,edge,m6)]
    return fresh+archives


def load_proof(inputs):
    path, = [Path(p) for p in inputs if Path(p).name=='edge-proof.json']
    return prior.read_json(path)['proofs']


def calibration(base,s,cadence):
    _, longer, stress, longer_plan, stress_plan, *_ = base
    sources = [('641107',stress/'interior-clean',stress_plan['load_at_s']),
               ('681107',longer/'fresh-clean',longer_plan['load_at_s'])]
    periods = [cadence['dense_period_s'],*cadence['candidate_period_s']]
    times = {period:{} for period in periods}
    evidence = []
    with prior.estimation_guard():
        for seed,source,event in sources:
            n,frames = load(source,s.experiment,s.conf)
            folder = TRANSITION/'development'/seed
            proof = prior.read_json(folder/'evidence'/'edge-proof.json')['proofs']
            classifier = witness.OfferClassifier(frames,proof)
            _,ordinary = hold_replay.read_drafts(folder/'control',frames)
            for period in periods:
                proposals,counters = stream(frames,n,s,classifier,ordinary,period,cadence['comparison_max_age_s'])
                t = {p.value.tick:i for i,p in proposals.items() if p.confirmation['proposed_oldest_tick']>=tick(event)}
                times[period].update({(seed,p):i for p,i in t.items()})
                evidence.append(dict(seed=seed,period_s=period,opportunities=t,counters=counters))
    chosen = choose(times,cadence)
    dense = times[cadence['dense_period_s']]
    delay = max((times[chosen][key]-t for key,t in dense.items()),default=0)*prior.PERIOD if chosen else None
    return dict(period_s=chosen,development=evidence,dense_opportunities=len(dense),maximum_extra_s=delay)


def worker(root,index):
    plan,(previous,(hold,edge,_,(early,original,base))) = configuration()
    s = settings(early,original,base)
    group,name,source,archive = tasks(root,plan,previous,hold,edge,original[1])[index]
    dest = root/'replay'/group/name
    fixed = prior.read_json(TRANSITION/'transition-calibration.json')
    short = prior.read_json(ARCHIVE/'sequential-calibration.json')
    schedule = prior.read_json(root/'schedule-calibration.json')['period_s']
    with prior.estimation_guard():
        n,frames = load(source,s.experiment,s.conf)
        if archive is None:
            drafts,draft_seal,proof,inputs = prepare_base(dest,source,n,frames,s)
        else:
            frozen = prior.read_json(ARCHIVE/'sealed-before-scoring.json')[archive]
            baseline = frozen['sequential']
            draft_seal = frozen['drafts']
            drafts = Path(frozen['drafts_path'])
            control = ARCHIVE/'replay'/archive/'sequential'
            inputs = frozen['inputs']['hashes']
            check_hashes(inputs)
            check_hashes(draft_seal['hashes'])
            check_hashes(baseline['hashes'])
            proof = load_proof(inputs)
        classifier = witness.OfferClassifier(frames,proof)
        staged,decisions = hold_replay.read_drafts(drafts,frames)
        new,counters = stream(frames,n,s,classifier,decisions,schedule,plan['scheduler']['comparison_max_age_s'])
        assert not set(new)&set(decisions)
        ledger = dest/'additional-confirmations.jsonl'
        dest.mkdir(parents=True,exist_ok=True)
        with ledger.open('x',encoding='utf-8') as f:
            for stamp,draft in new.items():
                f.write(json.dumps(dict(draft.confirmation,packet_sha256=frames[stamp]['sha'],gate_open=frames[stamp]['gate']),
                                     allow_nan=False)+'\n')
        status = dest/'scheduler.json'
        prior.write_json(status,dict(period_s=schedule,checked=counters,provisional=len(new),
                                     provisional_while_closed=sum(not frames[i]['gate'] for i in new)))

        def replay(target):
            checks = hold_replay.replay(target,source,drafts,frames,n,hold['hold'],fixed,s.conf,s.guard,s.calibration,
                                        s.experiment['fit'],s.warm)
            seal = reconstruct(target,source,n)
            seal['hashes'].update(checks)
            return seal

        with patch.object(guarded_motion,'evidence',classifier.classify):
            if archive is None:
                control = dest/'control-sequential'
                with patch.object(hold_replay,'TransitionHold',lambda cfg,law,expiry:
                                  SequentialHold(cfg,law,expiry,previous['sequential'],short)):
                    baseline = replay(control)
            with (patch.object(hold_replay,'read_drafts',return_value=(staged|new,decisions)),
                  patch.object(hold_replay,'TransitionHold',lambda cfg,law,expiry:
                               BetweenFitsHold(cfg,law,expiry,previous['sequential'],short))):
                variant = replay(dest/'between')
    data = prior.read_json(source/'capture-seal.json')
    prior.write_json(dest/'item-sealed.json',dict(control=baseline,control_path=str(control),ordinary=draft_seal,
        ordinary_path=str(drafts),between=variant,inputs={'hashes':dict(inputs,**data['files'])},
        scheduler={'hashes':{str(p):prior.link.sha(p) for p in (ledger,status)}}))


def run(root):
    plan,(previous,(hold,edge,_,(early,original,base))) = configuration()
    snapshot = paired.workspace_snapshot()
    captured = prior.read_json(root/'capture-frozen.json')
    assert captured['protocol']==plan and captured['workspace']==snapshot
    files = dict(captured['files'])
    files.update({str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'between.py')})
    check_hashes(files)
    assert captured['source_seals']==verify_sizes_and_hashes(root,[r['name'] for r in plan['cases']])
    learned = calibration(base,settings(early,original,base),plan['scheduler'])
    rule = root/'schedule-calibration.json'
    prior.write_json(rule,learned)
    files[str(rule)] = prior.link.sha(rule)
    prior.write_json(root/'replay-frozen.json',dict(protocol=plan,files=files,workspace=snapshot))
    print('Frozen schedule',learned['period_s'],'dense opportunities',learned['dense_opportunities'],flush=True)
    work = tasks(root,plan,previous,hold,edge,original[1])
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                        '--output',str(root),'--index',str(i)],check=True):(g,name) for i,(g,name,_,_) in enumerate(work)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed',*jobs[job],flush=True)
    seals = {f'{g}/{name}':prior.read_json(root/'replay'/g/name/'item-sealed.json') for g,name,_,_ in work}
    for item in seals.values():
        for field in ('between','ordinary','control','inputs','scheduler'):
            check_hashes(item[field]['hashes'])
    check_hashes(files)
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
