"""Grade parameter dynamics and motion on the sealed acceptance corpus."""

import argparse
from collections import Counter
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from setup_regression import configuration, confirmation_plans, paired, prior
from reconstruct import HELD
from motion import CHANNELS
from run_confirm import read_csv
from score_motion import assess, rate
from score_trajectory import contains


def read_parameters(target, seal):
    rows=prior.table(target/'parameters.csv')
    with (target/'parameter-receipts.jsonl').open(encoding='utf-8') as f:
        records={r['commit_tick']:r for r in map(json.loads,f)}
    assert len(rows)==seal['frames'] and len(records)==seal['receipts']
    for i,row in enumerate(rows):
        if i:
            assert row['motion_applied_version']==rows[i-1]['profile_updates']
        receipt=records.get(i)
        assert (receipt is not None)==(row['profile_updated']=='True')
        if receipt:
            original=receipt['source_region']
            checked=receipt['confirmation']
            assert checked['validated_tick']==i and checked['validation_oldest_tick']>original['tick']
            assert checked['validation_frames']==201 and row['gate_open']=='True'
            assert row['profile_region_id']==original['id'] and int(row['profile_updates'])==receipt['version']
        elif i:
            assert all(row['profile_'+k]==rows[i-1]['profile_'+k] for k in HELD)
    return rows,records


def audit_transition(rows, receipts, event, band):
    t=event['t']
    true=np.asarray(event['after'])
    post={i:r for i,r in receipts.items() if float(rows[i]['t'])>=t}
    mixed=[]
    missed=0
    for index,record in post.items():
        check=record['confirmation']
        region=record['source_region']['region']
        inside,_=contains(region,true)
        if check['proposed_oldest_tick']*prior.PERIOD >= t-1e-9:
            missed+=not inside
            continue
        signed=100*(np.array([*region['value'],region['ku']])/true-1)
        prev=100*(np.array([float(rows[index-1]['profile_'+p]) for p in ('Cf_m','Cr_m','K_us')])/true-1)
        mixed.append(dict(commit_s=float(rows[index]['t']),proposal_oldest_s=check['proposed_oldest_tick']*prior.PERIOD,
            future_oldest_s=check['validation_oldest_tick']*prior.PERIOD,
            future_fully_post_event=check['validation_oldest_tick']*prior.PERIOD>=t-1e-9,
            region_contains_both=inside,signed_error_pct=signed.tolist(),
            worsened_max_ratio_error=bool(max(abs(signed[:2]))>max(abs(prev[:2]))+1e-9),
            left_ratio_band=bool(max(abs(prev[:2]))<=band and max(abs(signed[:2]))>band)))
    return dict(post_receipts=len(post),pure_receipts=len(post)-len(mixed),pure_ratio_region_misses=missed,
                mixed_receipts=mixed)


def checkpoint(rows, stamps, gate, event, thresholds):
    limit=round(thresholds['max_gate_open_s']/prior.PERIOD)
    reached=np.flatnonzero(np.cumsum((stamps>event['t'])&gate)>=limit)
    if not len(reached):
        return None
    i=int(reached[0])
    state=np.array([float(rows[i]['profile_'+key]) for key in ('Cf_m','Cr_m','K_us')])
    return dict(wall_s=float(stamps[i]-event['t']),errors_pct=(100*(state/event['after']-1)).tolist(),
                version=int(rows[i]['profile_updates']))


def score_case(target, old, comparator, label, verify, seals, baseline, motion):
    rows,receipts=read_parameters(target,verify)
    source=prior.read_json(old/'capture-seal.json')
    raw=Path(source['source'])
    data=Path(source['data'])
    gt=prior.table(data/(data.name+'-gt.csv'))
    stamps=np.array([float(r['t']) for r in rows])
    assert np.array_equal(stamps,[float(r['t']) for r in gt])
    gate=np.array([r['gate_open']=='True' for r in rows])
    thresholds=baseline['thresholds']
    phase=label['case']
    output=dict(case=phase,policy=label['policy'],frames=len(rows),receipts=len(receipts),
                trace=str(target/'parameters.csv'),hold_reasons=prior.read_json(target/'sealed.json')['counts'])
    if 'event' not in label['point']:
        spec=next(c for c in baseline['cases'] if c['name']==phase)
        after='steering_taper_s' in spec
        with patch.object(prior,'METHODS',('profile',)):
            stable=prior.score_straight(rows,gt,spec['straight_window'],thresholds,after)
        stable['after_learning_required']=after
        return dict(output,straight=stable)

    event=label['point']['event']
    target_params=np.where((stamps>=event['t'])[:,None],event['after'],event['before'])
    delta=np.asarray(event['after'][:2])-np.asarray(event['before'][:2])
    init=prior.read_json(raw/'runtime.json')['initial']['integral']['theta']
    is_load=label['policy']!='regression'
    point=prior.score_event(rows,target_params,gate,stamps,event['t'],thresholds,delta!=0,delta,
                            np.array(init),'profile',is_load)
    exact=checkpoint(rows,stamps,gate,event,thresholds)
    updates=audit_transition(rows,receipts,event,thresholds['ratio_band_pct'])

    assert prior.link.sha(comparator/'trace.csv.gz')==seals['sha256']
    fixed=read_csv(comparator/'trace.csv.gz')
    replayed=read_csv(target/'motion.csv.gz')
    assert all(a['t']==b['t'] and a['t']==c['t'] and a['gate_open']==b['gate_open']==c['gate_open']
               and a['score_valid']==b['score_valid'] for a,b,c in zip(fixed,replayed,rows,strict=True))
    eligible=np.array([r['score_valid']=='True' for r in fixed])
    post=stamps>=event['t']
    true=np.array([[np.deg2rad(float(r['Ego yaw rate'])),float(r['Ego lateral velocity']),
                    float(r['Ego lateral acceleration'])] for r in gt])
    models={'nominal':(fixed,'nominal'),'direct':(fixed,'learned_rho'),'confirmed':(replayed,'confirmed')}
    values={name:np.array([[float(row[m+'_'+key]) if row[m+'_'+key] else np.nan for key in CHANNELS]
                           for row in records]) for name,(records,m) in models.items()}
    assert all(np.isfinite(v[eligible]).all() for v in values.values())
    performance=assess(true,values,eligible&gate&post,gate&post,motion)
    return dict(output,event=event,point=point,direct_point=label['point']['profile'],
                tracking_audit=updates,at_10s_open=exact,motion=performance)


def main(root):
    plan,m6,motion_archive,_=configuration()
    frozen=prior.read_json(root/'experiment-frozen.json')
    seals=prior.read_json(root/'sealed-before-reference.json')
    assert set(seals)==set(plan['cases']) and frozen['workspace']==paired.workspace_snapshot()
    assert plan==frozen['protocol']
    assert all(prior.link.sha(Path(f))==h for f,h in frozen['files'].items())
    assert all(prior.link.sha(Path(f))==h for case in seals.values() for f,h in case['hashes'].items())
    reference=prior.read_json(m6/'summary.json')
    _,_,_,_,_,_,_,motion=confirmation_plans()
    baseline=prior.read_json(paired.PREVIOUS/'protocol.json')
    keyed={('controls/'+a['case'] if a['policy']=='regression' else
           f"seed-{a['case']['seed']}/{a['policy']}"):a for a in reference['cases']}
    comparators=prior.read_json(motion_archive/'all-traces-sealed.json')
    reports=[score_case(root/c,m6/c,motion_archive/c,keyed[c],seals[c],comparators[c],baseline,motion)
             for c in plan['cases']]
    a05=[r for r in reports if 'straight' in r]
    a06=next(r for r in reports if r['case']=='ac06_cf10')
    a07=[r for r in reports if r['policy']!='regression']
    assert all(r['at_10s_open'] is not None for r in a07)
    grades={name:rate([r['motion'] for r in reports if 'motion' in r],name,motion)
            for name in ('nominal','direct','confirmed')}
    assert all(prior.link.sha(Path(f))==h for case in seals.values() for f,h in case['hashes'].items())
    assert frozen['workspace']==paired.workspace_snapshot()
    prior.write_json(root/'summary.json',dict(cases=reports,motion_grades=grades,
       ac05_pass=all(r['straight']['passes']['profile'] for r in a05),ac06_pass=a06['point']['pass_ratio_event'],
       ac07_pass=sum(r['point']['pass_ratio_event'] for r in a07),ac07_total=len(a07),
       frames=sum(r['frames'] for r in reports),receipts=sum(r['receipts'] for r in reports),
       references_opened_after_seal=True,UI_M6_locked=True,upstream_updates=0))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
