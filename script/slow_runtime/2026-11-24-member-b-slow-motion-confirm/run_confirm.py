"""Calibrate only on the archived clean arm, seal replays, then grade both sets."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import gzip
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

from capture_confirm import HERE, configuration, paired, prior
from capture_stress import mount_offset_deg
from confirm import replay
from motion import CHANNELS
from run_m6 import calibration_data
from run_stress import verify_sizes_and_hashes
from score_motion import assess, rate
from validation import load, train


MODES=('nominal','guarded','edge','confirmed')


def read_csv(path):
    with gzip.open(path,'rt',encoding='utf-8',newline='') as f:
        return list(csv.DictReader(f))


def items(root, p, old, previous_stress):
    return [(root/'archived'/c['name'],old/c['name'],c,previous_stress['load_at_s'])
            for c in previous_stress['cases']]+[
            (root/'fresh'/c['name'],root/c['name'],c,p['load_at_s']) for c in p['cases']]


def score(output, source, case, event_s, motion):
    frames=read_csv(output/'motion.csv.gz')
    baseline=read_csv(source/'motion.csv.gz')
    s=prior.read_json(source/'capture-seal.json')
    dataset=Path(s['data'])
    gt=prior.table(dataset/(dataset.name+'-gt.csv'))
    t=np.array([float(f['t']) for f in frames])
    assert np.array_equal(t,[float(x['t']) for x in gt])
    assert all(f['t']==b['t'] and f['gate_open']==b['gate_open'] and f['score_valid']==b['score_valid']
               for f,b in zip(frames,baseline,strict=True))
    scores={}
    for label in MODES:
        rows=baseline if label in ('nominal','guarded') else frames
        scores[label]=np.array([[float(f[label+'_'+k]) if f[label+'_'+k] else np.nan for k in CHANNELS] for f in rows])
    truth=np.array([[np.deg2rad(float(g['Ego yaw rate'])),float(g['Ego lateral velocity']),
                     float(g['Ego lateral acceleration'])] for g in gt])
    gate=np.asarray([f['gate_open']=='True' for f in frames])
    valid=np.asarray([f['score_valid']=='True' for f in frames])
    after=t>=event_s
    assert all(np.isfinite(y[valid]).all() for y in scores.values())
    event=round(event_s/prior.PERIOD)
    with (output/'validation.jsonl').open(encoding='utf-8') as f:
        proofs=list(map(json.loads,f))
    resolved=[r for r in proofs if 'validated_tick' in r]
    assert all(r['validation_oldest_tick']>r['proposed_tick'] for r in resolved)
    for r in resolved:
        if r['reason']=='confirmed':
            i=r['validated_tick']
            assert gate[i] and frames[i]['confirmed_version']!=str(r['published_version'])
            if i+1<len(frames):
                assert frames[i+1]['confirmed_version']==str(r['published_version'])
    pure=[r for r in resolved if r['proposed_oldest_tick']>=event]
    accepted=[r for r in pure if r['reason']=='confirmed']
    ids={str(r['published_version']) for r in accepted}
    certified=np.asarray([f['confirmed_version'] in ids for f in frames])
    post=assess(truth,scores,gate&valid&after,gate&after,motion)
    confirmed=assess(truth,scores,gate&valid&after&certified,gate&after&certified,motion)
    with gzip.open(source/'m6-isolated'/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        offered={r['tick']:r for r in map(json.loads,f)}
    assert len(proofs)==len(offered)
    edge_current=[r for r in proofs if r['tick']>=event and
                  offered[r['tick']]['support']['earliest_dynamic_source_tick']>=event]
    fully_post_failure=Counter(k for r in pure for k in r['failed_metrics'])
    fresh_holds=Counter(r['reason'] for r in edge_current)
    first=min((r['tick'] for r in accepted),default=None)
    return dict(case=case,post_event=post,after_confirmed=confirmed,
        pure_validation_count=len(pure),pure_confirmed=len(accepted),pure_failure_metrics=dict(fully_post_failure),
        pure_eligible_offer_reasons=dict(fresh_holds),pure_gate_s=float(np.count_nonzero(gate&after)*prior.PERIOD),
        first_confirmed_wall_s=(first-event)*prior.PERIOD if first is not None else None,
        first_confirmed_gate_s=float(np.count_nonzero(gate&(t>event_s)&(t<=first*prior.PERIOD))*prior.PERIOD)
            if first is not None else None,
        pure_checks=[r for r in pure],sealed=str(output/'sealed.json'))


def pair_audit(root, p):
    tags=('fresh-clean','fresh-dropout','fresh-bias')
    seals=[prior.read_json(root/tag/'capture-seal.json') for tag in tags]
    assert len({prior.link.sha(Path(c['source'])/'trace.csv') for c in seals})==1
    clean,gap,bias=[{float(r['source_t']):r for r in prior.table(Path(x['sensor']))} for x in seals]
    a,b=next(c for c in p['cases'] if c['tilt']=='dropout')['dropout_s']
    assert gap=={t:r for t,r in clean.items() if not a<=t<b} and set(clean)==set(bias)
    drift=next(c for c in p['cases'] if c['tilt']=='bias')
    assert all(abs(float(bias[t]['angle_rad'])-float(row['angle_rad'])-
                   np.deg2rad(mount_offset_deg(drift,t)))<1e-12 for t,row in clean.items())
    return dict(equal_source_traces=True,missing_tilt_samples=len(clean)-len(gap))


def worker(root, index):
    p,old,stress,existing,experiment,_,motion=configuration()
    output,source,_,_=items(root,p,old,stress)[index]
    with prior.estimation_guard():
        nominal,frames=load(source,experiment,p['validation'])
        cutoff=prior.read_json(root/'confirmation-calibration.json')['limits']
        replay(output,frames,nominal,experiment,p['validation'],stress['guard'],
               calibration_data(existing),cutoff,motion['warmup_s'])


def main(root):
    p,old,stress,existing,experiment,_,motion=configuration()
    before=paired.workspace_snapshot()
    cap=prior.read_json(root/'capture-frozen.json')
    assert cap['workspace']==before and p==cap['protocol']
    hashes=dict(cap['files'],**{str(a):prior.link.sha(a) for a in
        (Path(__file__),HERE/'validation.py',HERE/'confirm.py',HERE/'prepare.py')})
    assert all(prior.link.sha(Path(f))==h for f,h in hashes.items())
    fresh=[c['name'] for c in p['cases']]
    assert prior.read_json(root/'comparators-sealed.json')==verify_sizes_and_hashes(root,fresh)
    assert prior.read_json(old/'all-estimates-sealed.json')==verify_sizes_and_hashes(old,[c['name'] for c in stress['cases']])
    prior.write_json(root/'experiment-frozen.json',hashes)
    nominal,development=load(old/p['development'],experiment,p['validation'])
    trained=train(nominal,development,p['validation'],stress['guard'],experiment,calibration_data(existing),
                  round(stress['load_at_s']/prior.PERIOD))
    prior.write_json(root/'confirmation-calibration.json',trained)
    calibration_hash=prior.link.sha(root/'confirmation-calibration.json')
    print('Frozen independent-window limits',trained['limits'],flush=True)
    work=items(root,p,old,stress)
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs={pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--index',str(i)],check=True):target for i,(target,_,_,_) in enumerate(work)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed disjoint replay',jobs[job].relative_to(root),flush=True)
    seals={str(target):prior.read_json(target/'sealed.json') for target,_,_,_ in work}
    for target,info in seals.items():
        assert prior.link.sha(Path(target)/'motion.csv.gz')==info['sha256']
        assert prior.link.sha(Path(target)/'validation.jsonl')==info['ledger_sha256']
    prior.write_json(root/'all-confirmations-sealed.json',seals)
    paired_capture=pair_audit(root,p)
    scores={'archived':[],'fresh':[]}
    for target,src,c,e in work:
        phase=target.parent.name
        s=score(target,src,c,e,motion)
        s['counts']=seals[str(target)]['counts']
        s['is_calibration_arm']=phase=='archived' and c['name']==p['development']
        scores[phase].append(s)
    grades={k:{m:rate([r['post_event'] for r in trials],m,motion) for m in MODES} for k,trials in scores.items()}
    assert before==paired.workspace_snapshot()
    assert prior.link.sha(root/'confirmation-calibration.json')==calibration_hash
    assert all(prior.link.sha(Path(f))==h for f,h in hashes.items())
    prior.write_json(root/'summary.json',dict(cases=scores,grades=grades,frames=sum(x['frames'] for x in seals.values()),
        calibration=trained,fault_pair=paired_capture,upstream_updates=0,UI_M6_locked=True))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--index',type=int)
    args=parser.parse_args()
    root=args.output.resolve()
    if args.index is None:
        main(root)
    else:
        worker(root,args.index)
