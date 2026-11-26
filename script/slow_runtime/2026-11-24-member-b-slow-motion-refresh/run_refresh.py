"""Replay confirmation renewal on sealed ordinary and supplemental decisions."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
from pathlib import Path
import shutil
import subprocess
import sys
from unittest.mock import patch

from capture_refresh import ANCHOR,HERE,SEQUENTIAL_RUN,TRANSITION,configuration,paired,prior,verify_sizes_and_hashes
from between import BetweenFitsHold, stream
from confirm import ELIGIBLE
import guarded_motion
import hold_replay
from reconstruct import reconstruct
from renewal import RenewedConfirmation
from replay_grid import check_hashes
from run_between import load_proof,tasks as previous_tasks
from run_hold import prepare_base,settings
from sequential import SequentialHold
from transition import Draft
from validation import load
import witness


def tasks(root,plan,between,seq,hold,edge,m6):
    new = [('fresh',case['name'],root/case['name'],None) for case in plan['cases']]
    archives = [('last_between' if group=='fresh' else group,name,source,f'{group}/{name}')
                for group,name,source,_ in previous_tasks(ANCHOR,between,seq,hold,edge,m6)]
    return new+archives


def reload_additional(path,frames,ordinary):
    out = {}
    with path.open(encoding='utf-8') as f:
        for record in map(json.loads,f):
            stamp,p = record['validated_tick'],record['proposed_tick']
            assert record.pop('packet_sha256')==frames[stamp]['sha']
            assert record.pop('gate_open')==frames[stamp]['gate']
            assert stamp not in ordinary and stamp not in out and record['evaluation_mode']=='between_fits'
            row = frames[p]
            proposal = row['offer']
            kind = ordinary[p]['offered_kind']
            assert kind in ELIGIBLE and row['identity']==frames[stamp]['identity']
            assert record['proposed_oldest_tick']==proposal['support']['earliest_dynamic_source_tick']
            out[stamp] = Draft(proposal['value'],proposal['region'],kind,record)
    return out


def worker(root,index):
    plan,between,seq,hold,edge,early,original,base = configuration()
    s = settings(early,original,base)
    group,name,source,archived = tasks(root,plan,between,seq,hold,edge,original[1])[index]
    case = root/'replay'/group/name
    case.mkdir(parents=True)
    fixed = prior.read_json(TRANSITION/'transition-calibration.json')
    sequential = prior.read_json(SEQUENTIAL_RUN/'sequential-calibration.json')
    schedule = prior.read_json(ANCHOR/'schedule-calibration.json')['period_s']
    added = case/'additional-confirmations.jsonl'
    stats = case/'scheduler.json'
    with prior.estimation_guard():
        n,frames = load(source,s.experiment,s.conf)
        if archived:
            reference = ANCHOR/'replay'/archived
            frozen = prior.read_json(ANCHOR/'sealed-before-scoring.json')[archived]
            for branch in ('control','between','ordinary','scheduler','inputs'):
                check_hashes(frozen[branch]['hashes'])
            draft_path = Path(frozen['ordinary_path'])
            ordinary_seal = frozen['ordinary']
            comparator = Path(frozen['control_path'])
            control_seal = frozen['control']
            unrenewed = reference/'between'
            unrenewed_seal = frozen['between']
            inputs = frozen['inputs']['hashes']
            proof = load_proof(inputs)
        else:
            draft_path,ordinary_seal,proof,inputs = prepare_base(case,source,n,frames,s)
        authority = witness.OfferClassifier(frames,proof)
        staging,events = hold_replay.read_drafts(draft_path,frames)
        if archived:
            shutil.copyfile(reference/added.name,added)
            shutil.copyfile(reference/stats.name,stats)
            supplements = reload_additional(added,frames,events)
        else:
            supplements,counters = stream(frames,n,s,authority,events,schedule,between['scheduler']['comparison_max_age_s'])
            with added.open('x',encoding='utf-8') as write:
                for i,d in supplements.items():
                    write.write(json.dumps(dict(d.confirmation,packet_sha256=frames[i]['sha'],gate_open=frames[i]['gate']),
                                           allow_nan=False)+'\n')
            prior.write_json(stats,dict(period_s=schedule,checked=counters,provisional=len(supplements),
                                       provisional_while_closed=sum(not frames[i]['gate'] for i in supplements)))
        assert not set(supplements)&set(events)

        def run(target,mechanism,drafts):
            def build(cfg,law,expiry):
                return mechanism(cfg,law,expiry,seq['sequential'],sequential)

            with (patch.object(hold_replay,'read_drafts',return_value=(drafts,events)),
                  patch.object(hold_replay,'TransitionHold',build)):
                receipt = hold_replay.replay(target,source,draft_path,frames,n,hold['hold'],fixed,s.conf,s.guard,
                                             s.calibration,s.experiment['fit'],s.warm)
            result = reconstruct(target,source,n)
            result['hashes'].update(receipt)
            return result

        with patch.object(guarded_motion,'evidence',authority.classify):
            if not archived:
                comparator = case/'control-sequential'
                unrenewed = case/'unrenewed'
                control_seal = run(comparator,SequentialHold,staging)
                unrenewed_seal = run(unrenewed,BetweenFitsHold,staging|supplements)
            updated = run(case/'between',RenewedConfirmation,staging|supplements)
    source_files = prior.read_json(source/'capture-seal.json')['files']
    prior.write_json(case/'item-sealed.json',dict(between=updated,control=control_seal,control_path=str(comparator),
        unrenewed=unrenewed_seal,unrenewed_path=str(unrenewed),ordinary=ordinary_seal,ordinary_path=str(draft_path),
        scheduler={'hashes':{str(p):prior.link.sha(p) for p in (added,stats)}},inputs={'hashes':dict(inputs,**source_files)}))


def run(root):
    plan,between,seq,hold,edge,_,original,_ = configuration()
    snapshot = paired.workspace_snapshot()
    capture = prior.read_json(root/'capture-frozen.json')
    assert capture['protocol']==plan and capture['workspace']==snapshot
    files = dict(capture['files'])
    files.update({str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'renewal.py')})
    check_hashes(files)
    assert capture['source_seals']==verify_sizes_and_hashes(root,[r['name'] for r in plan['cases']])
    prior.write_json(root/'replay-frozen.json',dict(protocol=plan,files=files,workspace=snapshot))
    arms = tasks(root,plan,between,seq,hold,edge,original[1])
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                        '--output',str(root),'--index',str(i)],check=True):(g,n) for i,(g,n,_,_) in enumerate(arms)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed refreshed and control replays',*jobs[job],flush=True)
    seals = {f'{g}/{n}':prior.read_json(root/'replay'/g/n/'item-sealed.json') for g,n,_,_ in arms}
    for item in seals.values():
        for branch in ('control','between','unrenewed','ordinary','scheduler','inputs'):
            check_hashes(item[branch]['hashes'])
    check_hashes(files)
    assert snapshot==paired.workspace_snapshot()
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
