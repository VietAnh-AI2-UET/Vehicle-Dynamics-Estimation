"""Run sealed M6 and the guarded motion replay, then score on declared cases."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import gzip
import json
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np

from capture_stress import HERE, effective, mount_offset_deg, paired, plans, prior
from guarded_motion import MODES
from motion import CHANNELS
import replay_stress
from run_m6 import calibration_data
from score_motion import assess, rate
from score_trajectory import linked_trace, score_event
from track import replay as fit


def worker(folder):
    protocol,existing,experiment,_,motion,_ = plans()
    settings = {k:experiment[k] for k in ('fit','tilt_sensor','static_bias','profile','score')}
    calibration = calibration_data(existing)
    fit(folder,calibration,settings)
    replay_stress.replay(folder,settings['tilt_sensor'],motion,protocol['guard'],calibration)


def verify_sizes_and_hashes(root, names):
    sealed = {}
    for name in names:
        folder = root/name
        m6 = prior.read_json(folder/'m6-isolated'/'sealed.json')
        assert all(prior.link.sha(Path(p))==h for p,h in m6['hashes'].items())
        assert prior.link.sha(folder/'blind-fits.jsonl.gz')==m6['blind_fit_sha256']
        motion = prior.read_json(folder/'motion-sealed.json')
        assert prior.link.sha(folder/'motion.csv.gz')==motion['sha256']
        assert motion['counts']['arrivals']==m6['updates'] and motion['counts']['frames']==m6['frame_count']
        sealed[name] = dict(m6=m6,motion=motion)
    return sealed


def check_sensor_triple(root, protocol):
    trio = ['interior-clean','interior-dropout','interior-bias']
    seals = [prior.read_json(root/name/'capture-seal.json') for name in trio]
    traces = [Path(seal['source'])/'trace.csv' for seal in seals]
    assert len({prior.link.sha(trace) for trace in traces})==1
    raw = [prior.table(Path(seal['sensor'])) for seal in seals]
    by_time = lambda rows:{float(r['source_t']):r for r in rows}
    clean,gap,bias = map(by_time,raw)
    drop_spec = next(c for c in protocol['cases'] if c['tilt']=='dropout')
    low,high = drop_spec['dropout_s']
    assert gap=={t:r for t,r in clean.items() if not low<=t<high}
    offset = next(c for c in protocol['cases'] if c['tilt']=='bias')
    assert set(clean)==set(bias)
    for t,row in clean.items():
        actual = float(bias[t]['angle_rad'])-float(row['angle_rad'])
        assert abs(actual-np.deg2rad(mount_offset_deg(offset,t)))<1e-12
        assert all(bias[t][k]==v for k,v in row.items() if k!='angle_rad')
    return dict(same_m5_trace=True,samples_missing=len(clean)-len(gap),aligned_fault_pairs=True)


def score_case(folder, case, protocol, baseline, motion):
    cap = prior.read_json(folder/'capture-seal.json')
    src,data,config = map(Path,(cap['source'],cap['data'],cap['config']))
    reference = next(c for c in baseline['cases'] if c['name']=='ac07_load300')
    plant = dict(reference,seed=case['seed'],event=[protocol['load_at_s'],*reference['event'][1:]])
    def planted_inertia(vehicle,mass,policy):
        return effective(vehicle,mass,case['rho_after_m2'])
    with patch.object(paired,'effective_vehicle',planted_inertia):
        base = paired.score_load(src,data,config,plant,'fixed_iz',baseline['thresholds'])
    source_rows,updates = linked_trace(folder,src)
    point = score_event(source_rows,base,updates,baseline['thresholds'])
    with gzip.open(folder/'motion.csv.gz','rt',encoding='utf-8',newline='') as f:
        rows = list(csv.DictReader(f))
    stamp = np.array([float(r['t']) for r in rows])
    assert np.array_equal(stamp,[float(r['t']) for r in source_rows])
    active = np.array([int(r['applied_version']) for r in rows])
    receipts = [i for i,r in enumerate(rows) if r['accepted_version']]
    assert all(str(active[i])!=rows[i]['accepted_version'] for i in receipts)
    assert all(str(active[i+1])==rows[i]['accepted_version'] for i in receipts if i+1<len(rows))
    assert all(float(r['applied_source_t'])<float(r['t']) for r in rows if r['applied_source_t'])
    gt = prior.table(data/(data.name+'-gt.csv'))
    assert np.array_equal(stamp,[float(r['t']) for r in gt])
    truth = np.array([[np.deg2rad(float(r['Ego yaw rate'])),float(r['Ego lateral velocity']),
                        float(r['Ego lateral acceleration'])] for r in gt])
    values = {mode:np.array([[float(r[mode+'_'+k]) if r[mode+'_'+k] else np.nan for k in CHANNELS] for r in rows])
              for mode in MODES}
    valid = np.array([r['score_valid']=='True' for r in rows])
    assert all(np.isfinite(y[valid]).all() for y in values.values())
    e = base['event']['t']
    post = stamp>=e
    gate = np.array([r['gate_open']=='True' for r in rows])
    common = post&gate&valid
    result = assess(truth,values,common,post&gate,motion)
    engaged = np.array([r['guard_reason']=='profile_used' for r in rows])
    applied = np.array([float(r['applied_rho']) for r in rows])
    pure = [u for u in updates.values() if u['support']['earliest_dynamic_source_tick']>=round(e/prior.PERIOD)]
    pure_accepted = [rows[u['tick']]['accepted_guard_reason'] for u in pure]
    outside = not 1.40<=case['rho_after_m2']<=1.74
    return dict(case=case,point=point,grades={m:rate([result],m,motion) for m in MODES},post_event=result,
        path=str(folder),causal_receipts=len(receipts),rho_only_guard=dict(pure_receipts=len(pure),
            pure_reasons=dict(Counter(pure_accepted)),used_frames=int((engaged&common).sum()),
            used_rho_range=[float(applied[engaged&common].min()),float(applied[engaged&common].max())] if (engaged&common).any() else None,
            outside_grid=outside,outside_adaptive_frames=int((engaged&common).sum()) if outside else 0,
            reasons=dict(Counter(r['guard_reason'] for r,ok in zip(rows,common) if ok)),
            unavailable_on_open=dict(Counter(r['reason'] for r,w in zip(rows,post&gate&~valid) if w))),
        metadata=prior.read_json(folder/'m6-isolated'/'sealed.json')['reasons'])


def main(root):
    protocol,_,_,baseline,motion,archive = plans()
    original = prior.read_json(root/'capture-frozen.json')
    snapshot = paired.workspace_snapshot()
    assert original['protocol']==protocol and original['workspace']==snapshot
    old = prior.read_json(archive/'replay-frozen.json')['files']
    folders = [c['name'] for c in protocol['cases']]
    import motion as base_motion
    import replay_motion as base_replay
    import score_motion as base_score
    paths = (Path(__file__),HERE/'guarded_motion.py',HERE/'replay_stress.py',
             Path(base_motion.__file__),Path(base_replay.__file__),Path(base_score.__file__))
    digests = dict(original['files'],**old)
    digests.update({str(p):prior.link.sha(p) for p in paths})
    assert all(prior.link.sha(Path(p))==h for p,h in digests.items())
    prior.write_json(root/'replay-frozen.json',digests)
    with ThreadPoolExecutor(max_workers=4) as pool:
        progress = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
            '--output',str(root),'--case',name],check=True):name for name in folders}
        for job in as_completed(progress):
            job.result()
            print('Sealed M6 and motion',progress[job],flush=True)
    sealed = verify_sizes_and_hashes(root,folders)
    prior.write_json(root/'all-estimates-sealed.json',sealed)
    triple = check_sensor_triple(root,protocol)
    results = [score_case(root/c['name'],c,protocol,baseline,motion) for c in protocol['cases']]
    total = {mode:rate([r['post_event'] for r in results],mode,motion) for mode in MODES}
    clean = [r['post_event'] for r in results if not r['rho_only_guard']['outside_grid'] and r['case']['tilt']=='clean']
    clean_scores = {mode:rate(clean,mode,motion) for mode in MODES}
    assert verify_sizes_and_hashes(root,folders)==sealed
    assert all(prior.link.sha(Path(p))==h for p,h in digests.items())
    assert paired.workspace_snapshot()==snapshot
    prior.write_json(root/'summary.json',dict(cases=results,scores=total,clean_in_grid_scores=clean_scores,fault_pair=triple,
        frames=sum(x['motion']['counts']['frames'] for x in sealed.values()),all_traces_before_reference=True,
        total_causal_receipts=sum(r['causal_receipts'] for r in results),UI_M6_locked=True,upstream_updates=0))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    root = args.output.resolve()
    if args.case is None:
        main(root)
    else:
        worker(root/args.case)
