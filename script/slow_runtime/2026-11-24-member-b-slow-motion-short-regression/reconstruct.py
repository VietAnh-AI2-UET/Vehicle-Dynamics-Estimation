"""Recover the committed parameter history from the independently checked receipts."""

import csv
import gzip
import json
from pathlib import Path

from setup_regression import prior


HELD = ('Cf_m','Cr_m','K_us','covariance','sigma_cf','sigma_cr','updates','region_id',
        'support_begin','support_end','validation_begin','validation_end')


def reconstruct(output, source, nominal):
    capture=prior.read_json(source/'capture-seal.json')
    raw=Path(capture['source'])
    runtime=prior.read_json(raw/'runtime.json')
    initial=runtime['initial']['integral']
    with gzip.open(source/'m6-isolated'/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        proposals={r['tick']:r for r in map(json.loads,f)}
    with (output/'validation.jsonl').open(encoding='utf-8') as f:
        receipts={r['validated_tick']:r for r in map(json.loads,f) if r['reason']=='confirmed'}
    cf,cr=initial['theta']
    ku=(nominal.lr_m/cf-nominal.lf_m/cr)/(nominal.lr_m+nominal.lf_m)
    covariance=initial['covariance']
    state=dict(Cf_m=cf,Cr_m=cr,K_us=ku,covariance=json.dumps(covariance),sigma_cf=covariance[0][0]**.5,
         sigma_cr=covariance[1][1]**.5,updates=0,region_id='',support_begin='',support_end='',
         validation_begin='',validation_end='')
    archive=output/'parameter-receipts.jsonl'
    destination=output/'parameters.csv'
    to_seconds=lambda tick: round(tick*prior.PERIOD,8)
    with (gzip.open(output/'motion.csv.gz','rt',encoding='utf-8',newline='') as dynamics,
          (raw/'trace.csv').open(encoding='utf-8',newline='') as b,
          (raw/'trace.csv').open(encoding='utf-8',newline='') as proposal_inputs,
          destination.open('x',encoding='utf-8',newline='') as f,
          archive.open('x',encoding='utf-8') as proof):
        sources={i:r for i,r in enumerate(csv.DictReader(proposal_inputs)) if i in proposals}
        columns=['t','gate_open','gate_reason','profile_updated','motion_applied_version']+['profile_'+k for k in HELD]
        writer=csv.DictWriter(f,fieldnames=columns)
        writer.writeheader()
        for tick,(measured,row) in enumerate(zip(csv.DictReader(b),csv.DictReader(dynamics),strict=True)):
            assert measured['t']==row['t'] and measured['gate_open']==row['gate_open']
            assert int(row['confirmed_version'])==state['updates']
            item=receipts.get(tick)
            if item:
                assert row['gate_open']=='True' and item['published_version']==state['updates']+1
                earlier=proposals[item['proposed_tick']]
                assert sources[item['proposed_tick']]['packet_sha256']==earlier['packet_sha256']
                assert sources[item['proposed_tick']]['gate_open']=='True'
                assert earlier['support']['earliest_dynamic_source_tick']==item['proposed_oldest_tick']
                assert item['validation_oldest_tick']>earlier['tick']
                shape=earlier['region']
                cf,cr=shape['value']
                state=dict(Cf_m=cf,Cr_m=cr,K_us=shape['ku'],
                    covariance=json.dumps(earlier['conditional_covariance']),sigma_cf=earlier['equivalent_scale'][0],
                    sigma_cr=earlier['equivalent_scale'][1],updates=item['published_version'],region_id=earlier['id'],
                    support_begin=to_seconds(item['proposed_oldest_tick']),support_end=to_seconds(earlier['tick']),
                    validation_begin=to_seconds(item['validation_oldest_tick']),validation_end=to_seconds(tick))
                proof.write(json.dumps(dict(commit_tick=tick,version=state['updates'],source_region=earlier,
                                 confirmation=item),allow_nan=False)+'\n')
            output_row={f'profile_{k}':v for k,v in state.items()}
            writer.writerow(dict(t=measured['t'],gate_open=measured['gate_open'],gate_reason=measured['gate_reason'],
                    profile_updated=bool(item),motion_applied_version=row['confirmed_version'],**output_row))
    assert state['updates']==len(receipts)
    return dict(frames=tick+1,receipts=len(receipts),hashes={str(f):prior.link.sha(f) for f in (
        output/'motion.csv.gz',output/'validation.jsonl',archive,destination)})
