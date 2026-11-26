"""Replay each Cf drop and control with three independent decision histories."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_ac06 import HERE, FORCE, LOCK, PARENT, configuration, prior, settings
from paired_witness import context, replay
from run_transition_rls import CALIBRATION, branch, make_witness
from force_learner import ForceLearner


FORCE_ARCHIVE=FORCE/'run-verified-02'


def sources(root,plan):
    fresh=prior.read_json(root/'capture'/'sealed.json')
    replay.check_hashes(fresh['files'])
    chosen={}
    for spec in plan['fresh']:
        case=spec['name']
        folder=root/'capture'/case
        assert fresh['cases'][case]==prior.read_json(folder/'capture-seal.json')
        chosen[case]=folder
    _,(_,_,_,archived,_,_,_,_)=context(PARENT)
    earlier=prior.read_json(PARENT/'verification-seal.json')['cases']
    for case in plan['controls']+plan['stress']:
        if case in earlier:
            folder=archived[case]
            assert earlier[case]['source_sha256']==prior.link.sha(folder/'capture-seal.json')
        else:
            category,seed=case.split('/')
            pair=FORCE_ARCHIVE/'capture'/'verification'/seed
            kind='load' if category=='near-edge' else 'bank'
            folder=pair/kind
            force_seal=FORCE_ARCHIVE/'verification-seal.json'
            assert prior.link.sha(force_seal)==plan['force_archive_seal']
            sealed=prior.read_json(force_seal)['cases'][f'{seed}/{kind}']
            assert sealed['source_sha256']==prior.link.sha(folder/'capture-seal.json')
        chosen[case]=folder
    return chosen


def fingerprints():
    paths=(Path(__file__),HERE/'protocol.json',HERE/'score_ac06.py',HERE/'force_learner.py',LOCK,CALIBRATION)
    return {str(p):prior.link.sha(p) for p in paths}


def run_force(output,rows,nominal,variant,rules,prepared,options,flags,threshold):
    trace=[]
    duration=flags['duration_s']
    forecast=make_witness(rows,nominal,options.experiment['fit'],duration,rules['minimum_speed_mps'])
    limits=prior.read_json(CALIBRATION)['selected']['limits']

    def make(*args):
        return ForceLearner(*args,rows=rows,forecast=forecast,limits=limits,threshold=threshold,restart=True,
            witness_duration=replay.tick(duration),maximum_wait=replay.tick(flags['max_wall_s']),
            recheck=replay.tick(flags['check_every_s']),shift=flags['minimum_shift_fraction'],note_event=trace.append)

    previous=replay.receipt
    def receipt(rows,proof,check,stamp,learner,rho):
        value=previous(rows,proof,check,stamp,learner,rho)
        value.update(learner.publication)
        witness=value['witness']
        assert witness['oldest_tick']>check.end and witness['force_gain_mps2']>=threshold
        assert witness['held_version']==value['version']-1 and witness['gate']
        return value

    with patch.object(replay,'Learner',make),patch.object(replay,'receipt',receipt):
        data=replay.replay(output,rows,nominal,variant,rules,prepared,options.warm)
    ledger=output/'decision-events.json'
    prior.write_json(ledger,trace)
    data['hashes'][str(ledger)]=prior.link.sha(ledger)
    return data


def worker(root,case):
    plan=configuration()
    source=sources(root,plan)[case]
    flags,rules,s,variant=settings()
    out=root/'replay'/case
    with prior.estimation_guard():
        nominal,rows=replay.collect(source,s)
        prepared=replay.windows(rows,nominal,rules,replay.tick(variant['window_s']),True)
        trials={}
        for name in plan['policies']:
            target=out/name
            if name=='force':
                trials[name]=run_force(target,rows,nominal,variant,rules,prepared,s,flags,plan['force_threshold_mps2'])
            else:
                mode='restart' if name=='restart' else 'both'
                trials[name]=branch(target,rows,nominal,variant,rules,prepared,s,mode,flags)
            print('Sealed',case,name,trials[name]['updates'],flush=True)
    prior.write_json(out/'sealed.json',dict(source=str(source),source_sha=prior.link.sha(source/'capture-seal.json'),
        trials=trials,upstream_updates=0,UI_M6_locked=True))


def run(root):
    plan=configuration()
    inventory=sources(root,plan)
    files=fingerprints()
    (root/'replay').mkdir(exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                       '--root',str(root),'--case',case],check=True) for case in inventory]
        for job in jobs:
            job.result()
    assert files==fingerprints()
    prior.write_json(root/'sealed-before-scoring.json',dict(implementation=files,
        cases={case:prior.read_json(root/'replay'/case/'sealed.json') for case in inventory}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--case')
    a=p.parse_args()
    if a.case:
        worker(a.root.resolve(),a.case)
    else:
        run(a.root.resolve())
