"""Calibrate against archived captures, then replay the frozen variant on fresh cases."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_marker_study import HERE, AC06, ARCHIVE, ac06_plan, configuration, prior
from paired_witness import replay
from run_ac06 import run_force, settings, sources
from run_transition_rls import CALIBRATION, make_witness
from causal_marker import MarkedForceLearner, raw_evidence


ADDITIONAL='ac05-after-cf-1636706'


def inventory(root,group):
    plan=configuration()
    old=sources(ARCHIVE,ac06_plan())
    sealed=prior.read_json(ARCHIVE/'sealed-before-scoring.json')['cases']
    supplement=ARCHIVE/'additional-ac05'
    old['additional-ac05']=supplement/ADDITIONAL
    chosen={}
    names=plan['development'] if group=='development' else plan['verification_archive']
    for case in names:
        source=old[case]
        checksum=(sealed[case]['source_sha'] if case in sealed
                  else prior.read_json(supplement/'sealed-before-scoring.json')['source_sha256'])
        assert prior.link.sha(source/'capture-seal.json')==checksum
        chosen[case]=source
    if group=='verification':
        capture=prior.read_json(root/'capture'/'sealed.json')
        assert prior.link.sha(HERE/'protocol.json')==capture['protocol_sha256']
        assert prior.link.sha(HERE/'capture_marker_study.py')==capture['script_sha256']
        for spec in plan['fresh']:
            case=spec['name']
            source=root/'capture'/case
            assert prior.link.sha(source/'capture-seal.json')==capture['source_hashes'][case]
            chosen[case]=source
    return plan,chosen


def code_hashes():
    inputs=(Path(__file__),HERE/'protocol.json',HERE/'causal_marker.py',HERE/'score_marker_study.py',
            AC06/'run_ac06.py',AC06/'force_learner.py',CALIBRATION)
    return {str(path):prior.link.sha(path) for path in inputs}


def marked_branch(output,rows,n,variant,rules,prepared,s,flags,threshold,policy,detector,evidence):
    duration=flags['duration_s']
    forecast=make_witness(rows,n,s.experiment['fit'],duration,rules['minimum_speed_mps'])
    scale=prior.read_json(CALIBRATION)['selected']['limits']
    notes,markers=[],[]

    def learner(*args):
        return MarkedForceLearner(*args,rows=rows,forecast=forecast,limits=scale,threshold=threshold,
            restart=True,witness_duration=replay.tick(duration),maximum_wait=replay.tick(flags['max_wall_s']),
            recheck=replay.tick(flags['check_every_s']),shift=flags['minimum_shift_fraction'],
            note_event=notes.append,policy=policy,evidence=evidence,raw_plan=detector,marker_log=markers.append)

    former=replay.receipt
    def receipt(rows,first,second,stamp,m6,rho):
        r=former(rows,first,second,stamp,m6,rho)
        r.update(m6.publication)
        proof=r['witness']
        assert proof['oldest_tick']>second.end and proof['force_gain_mps2']>=threshold
        assert proof['held_version']==r['version']-1 and proof['gate']
        return r

    with patch.object(replay,'Learner',learner),patch.object(replay,'receipt',receipt):
        result=replay.replay(output,rows,n,variant,rules,prepared,s.warm)
    for file,events in [('decision-events.json',notes),('markers.json',markers)]:
        path=output/file
        prior.write_json(path,events)
        result['hashes'][str(path)]=prior.link.sha(path)
    return result


def selected_policies(root,plan,group):
    if group=='development':
        return plan['policies']
    lock=prior.read_json(root/'locked-marker.json')
    assert lock['development_sha256']==prior.link.sha(root/'development-seal.json')
    assert lock['implementation']==code_hashes()
    return ['force',lock['policy']]


def worker(root,group,case):
    plan,chosen=inventory(root,group)
    policies=selected_policies(root,plan,group)
    source=chosen[case]
    flags,rules,s,variant=settings()
    threshold=ac06_plan()['force_threshold_mps2']
    out=root/group/case
    with prior.estimation_guard():
        nominal,rows=replay.collect(source,s)
        prepared=replay.windows(rows,nominal,rules,replay.tick(variant['window_s']),True)
        detector=plan['raw_marker']
        scales=prior.read_json(CALIBRATION)['selected']['limits']
        evidence=raw_evidence(rows,nominal,s,rules,detector,scales) if any(p.startswith('raw-') for p in policies) else {}
        trials={}
        for policy in policies:
            if policy=='force':
                trials[policy]=run_force(out/policy,rows,nominal,variant,rules,prepared,s,flags,threshold)
            else:
                trials[policy]=marked_branch(out/policy,rows,nominal,variant,rules,prepared,s,flags,threshold,
                                            policy,detector,evidence)
            print('Sealed marker',group,case,policy,trials[policy]['updates'],flush=True)
    prior.write_json(out/'case-seal.json',dict(source_sha256=prior.link.sha(source/'capture-seal.json'),
        variants=trials,M3_updates=0,UI_M6_locked=True))


def run(root,group):
    plan,chosen=inventory(root,group)
    selected_policies(root,plan,group)
    files=code_hashes()
    (root/group).mkdir(exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
              '--root',str(root),'--group',group,'--case',case],check=True) for case in chosen]
        for job in jobs:
            job.result()
    assert files==code_hashes()
    prior.write_json(root/(group+'-seal.json'),dict(implementation=files,cases={
        case:prior.read_json(root/group/case/'case-seal.json') for case in chosen},locked_sha256=(
        prior.link.sha(root/'locked-marker.json') if group=='verification' else None)))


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
