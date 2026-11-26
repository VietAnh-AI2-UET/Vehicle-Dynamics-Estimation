"""Replay the same raw estimator with each transition intervention toggled independently."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_transition_rls import HERE, PREVIOUS, prior
import replay_raw_rls as replay
from run_raw_rls import implementation as parent_implementation, options as parent_options
from transition import Draft, window_statistics
from transition_learner import TransitionLearner


OLD=PREVIOUS/'run-verified'
CALIBRATION=HERE.parent/'2026-11-24-member-b-slow-motion-transition-hold/run-verified/transition-calibration.json'
VARIANTS={'baseline':(False,False),'witness':(True,False),'restart':(False,True),'both':(True,True)}


def context(root):
    plan=prior.read_json(HERE/'protocol.json')
    assert all(prior.link.sha(OLD/p)==h for p,h in plan['anchor'].items())
    parent,archive,refresh,sources,original,base,settings=parent_options(OLD)
    for case in plan['cases']+plan['negative_controls']:
        sources[case['name']]=root/'capture'/case['name']
    selected=prior.read_json(OLD/'selected.json')['variant']
    assert selected['inertia']=='joint'
    return plan,(parent,archive,refresh,sources,original,base,settings,selected)


def implementation():
    files=(HERE/'protocol.json',Path(__file__),HERE/'transition_learner.py',HERE/'score_transition_rls.py',
           HERE/'capture_transition_rls.py',CALIBRATION)
    return dict(parent_implementation(),**{str(path):prior.link.sha(path) for path in files})


def make_witness(rows,nominal,fit,seconds,minimum_speed):
    rule=prior.read_json(CALIBRATION)['selected']
    assert rule['duration_s']==seconds
    frames=[]
    for row in rows:
        record=dict(identity=row['identity'],oldest=row['oldest'])
        if row['sample'] is not None and row['sample'][0]>minimum_speed:
            v,delta,g,r,force=row['sample']
            record.update(speed=v,steer=delta,g=g,channels=(r,force),tilt_status='qualified_tilt')
        frames.append(record)

    def check(candidate,stamp,identity):
        value=replay.Accepted(candidate.stamp,0,identity,*map(float,candidate.theta))
        draft=Draft(value,{},'profile_used',dict(validation_start_tick=candidate.second.first,
                                                validated_tick=candidate.stamp))
        statistics=window_statistics(draft,frames,stamp,seconds,nominal,fit)
        if statistics is None:
            return None
        failed=[metric for metric,limit in rule['limits'].items() if statistics['metrics'][metric]>limit]
        return dict(statistics,failed_metrics=failed)

    return check


def branch(target,rows,n,variant,rules,prepared,settings,policy,flags):
    use_witness,restart=VARIANTS[policy]
    if policy=='baseline':
        return replay.replay(target,rows,n,variant,rules,prepared,settings.warm)
    duration,wait,recheck,shift=(flags[name] for name in ('duration_s','max_wall_s','check_every_s','minimum_shift_fraction'))
    witness=make_witness(rows,n,settings.experiment['fit'],duration,rules['minimum_speed_mps']) if use_witness else None
    trace=[]
    def factory(*args):
        return TransitionLearner(*args,restart=restart,witness=witness,witness_duration=replay.tick(duration),
                                 maximum_wait=replay.tick(wait),recheck=replay.tick(recheck),shift=shift,
                                 note_event=trace.append)

    original_receipt=replay.receipt
    def receipt(rows,proof,check,stamp,learner,rho):
        record=original_receipt(rows,proof,check,stamp,learner,rho)
        record.update(learner.publication)
        future=record['witness']
        if future is not None:
            assert future['oldest_tick']>check.end
        return record

    with patch.object(replay,'Learner',factory),patch.object(replay,'receipt',receipt):
        result=replay.replay(target,rows,n,variant,rules,prepared,settings.warm)
    ledger=target/'decision-events.json'
    prior.write_json(ledger,trace)
    result['hashes'][str(ledger)]=prior.link.sha(ledger)
    return result


def worker(root,group,case):
    plan,(parent,_,_,sources,_,_,settings,variant)=context(root)
    source=sources[case]
    rules=parent['rules']
    with prior.estimation_guard():
        nominal,rows=replay.collect(source,settings)
        prepared=replay.windows(rows,nominal,rules,replay.tick(variant['window_s']),True)
        results={}
        for policy in VARIANTS:
            target=root/group/case/policy
            results[policy]=branch(target,rows,nominal,variant,rules,prepared,settings,policy,plan['witness'])
            print('Sealed',group,case,policy,results[policy]['updates'],flush=True)
    prior.write_json(root/group/case/'case-seal.json',dict(source=str(source),
        source_sha256=prior.link.sha(source/'capture-seal.json'),variants=results))


def run(root,group):
    plan,(_,_,_,sources,*_)=context(root)
    code=implementation()
    captured=prior.read_json(root/'capture'/'weather-sealed.json')
    assert captured['protocol_sha256']==prior.link.sha(HERE/'protocol.json')
    selected=root/'selected.json'
    if group=='verification':
        code_chosen=prior.read_json(root/'development-seal.json')['implementation']
        assert code==code_chosen and prior.read_json(selected)['development_sha256']==prior.link.sha(root/'development-seal.json')
    cases=plan[group]
    for case in cases:
        if case in captured['captures']:
            assert captured['captures'][case]==prior.read_json(sources[case]/'capture-seal.json')
    (root/group).mkdir(parents=True,exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        tasks=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                       '--root',str(root),'--group',group,'--case',case],check=True) for case in cases]
        for task in tasks:
            task.result()
    assert code==implementation()
    prior.write_json(root/(group+'-seal.json'),dict(implementation=code,
        selection_sha256=prior.link.sha(selected) if group=='verification' else None,
        cases={case:prior.read_json(root/group/case/'case-seal.json') for case in cases}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--group',choices=('development','verification'),required=True)
    p.add_argument('--case')
    a=p.parse_args()
    if a.case:
        worker(a.root.resolve(),a.group,a.case)
    else:
        run(a.root.resolve(),a.group)
