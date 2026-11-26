"""Check held states against the sealed update log, then score AC-05 through AC-07."""

from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from capture_m6 import paired, prior
from track import encode


METHOD = 'profile'
PRESERVED = ('Cf_m','Cr_m','K_us','sigma_cf','sigma_cr','conditional_sigma_cf','conditional_sigma_cr',
             'covariance','updates','region_id','support_begin','support_end','ku_narrow')


def linked_trace(folder, source):
    original = prior.table(source/'trace.csv')
    replayed = prior.table(folder/'m6-isolated'/'trace.csv')
    with gzip.open(folder/'m6-isolated'/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        regions = {int(row['sequence']):row for row in map(json.loads,f)}
    previous = None
    for i,(raw,state) in enumerate(zip(original,replayed,strict=True)):
        assert raw['t']==state['t'] and raw['gate_open']==state['gate_open']
        assert raw['packet_sha256']==state['packet_sha256'] and raw['gate_reason']==state['gate_reason']
        assert raw['upstream_M6_locked']=='True' and raw['m3_parameter_version']=='0'
        version = int(state['profile_updates'])
        advanced = state['profile_updated']=='True'
        if i:
            assert version==int(previous['profile_updates'])+int(advanced)
        if advanced:
            assert state['gate_open']=='True' and version>0
            stored = regions[version]
            body = {k:v for k,v in stored.items() if k!='id'}
            assert stored['id']==hashlib.sha256(encode(body).encode('utf-8')).hexdigest()==state['profile_region_id']
            assert stored['tick']==i and stored['packet_sha256']==state['packet_sha256']
            assert stored['region']['value']==[float(state['profile_Cf_m']),float(state['profile_Cr_m'])]
            assert stored['region']['ku']==float(state['profile_K_us'])
            assert stored['conditional_covariance']==json.loads(state['profile_covariance'])
            assert stored['equivalent_scale']==[float(state['profile_sigma_cf']),float(state['profile_sigma_cr'])]
        elif previous:
            assert all(state[METHOD+'_'+key]==previous[METHOD+'_'+key] for key in PRESERVED)
        if version:
            age = float(state['profile_region_age_s'])
            assert age==round((i-regions[version]['tick'])*prior.PERIOD,8)
        else:
            assert not state['profile_region_age_s'] and not state['profile_region_id']
        raw.update({k:v for k,v in state.items() if k.startswith('profile_')})
        previous = state
    assert len(regions)==int(previous['profile_updates'])
    return original, regions


def contains(region, vector):
    matched = [component for component in region['components']
               if all(a<=v<=b for a,v,b in zip(component['lower'],vector[:2],component['upper']))]
    return bool(matched), any(c['ku_bounds'][0]<=vector[2]<=c['ku_bounds'][1] for c in matched)


def diagnostic_regions(rows, regions, t, event):
    post = t>=event['t']
    versions = np.array([int(r['profile_updates']) for r in rows])
    accepted = np.asarray([r['profile_updated']=='True' for r in rows])
    gate = np.asarray([r['gate_open']=='True' for r in rows])
    covers = {g:contains(o['region'],event['after']) for g,o in regions.items()}
    after = [g for g,record in regions.items() if t[record['tick']]>=event['t']]
    fresh = [g for g in after if regions[g]['support']['earliest_dynamic_source_tick']>=round(event['t']/prior.PERIOD)]
    count = lambda ids:sum(covers[g][0] for g in ids)
    stored = (versions>0)&post
    in_region = np.asarray([covers[g][0] if g else False for g in versions])
    includes_ku = np.asarray([covers[g][1] if g else False for g in versions])
    ages = np.array([float(r['profile_region_age_s']) if r['profile_region_age_s'] else np.nan for r in rows])
    closed = (~gate)&stored
    ku_narrow = sum(regions[g]['region']['ku_narrow'] for g in fresh)
    return dict(post_updates=len(after), pure_updates=len(fresh), pure_contained=count(fresh),
                pure_ku_contained=sum(covers[g][1] for g in fresh), pure_ku_narrow=ku_narrow,
                held_or_updated_ratio_region_coverage=float(in_region[stored].mean()) if stored.any() else None,
                held_or_updated_ku_region_coverage=float(includes_ku[stored].mean()) if stored.any() else None,
                post_gate_closed_holds_with_region=int(closed.sum()),
                post_max_region_age_s=float(ages[stored].max()) if stored.any() else None,
                accepted_wall_times_s=[round(float(t[regions[g]['tick']]-event['t']),8) for g in after],
                post_gate_reasons=dict(Counter(r['gate_reason'] for r,p in zip(rows,post) if p)),
                post_hold_reasons=dict(Counter(r['profile_reason'] for r,p,u in zip(rows,post,accepted) if p and not u)))


def at_gate_time(rows, event, thresholds):
    t = np.array([float(row['t']) for row in rows])
    gate = np.array([row['gate_open']=='True' for row in rows])
    exposure_ticks = np.cumsum((t>event['t'])&gate)
    target = round(thresholds['max_gate_open_s']/prior.PERIOD)
    winners = np.flatnonzero(exposure_ticks>=target)
    if not len(winners):
        return None
    sample = int(winners[0])
    row = rows[sample]
    truth = np.asarray(event['after'])
    values = {name:[float(row[name+'_'+axis]) for axis in ('Cf_m','Cr_m','K_us')]
              for name in (*prior.METHODS,METHOD)}
    return dict(t=t[sample], wall_s=round(float(t[sample]-event['t']),8),
                errors_pct={n:(100*(np.asarray(x)/truth-1)).tolist() for n,x in values.items()},
                region_age_s=float(row['profile_region_age_s']) if row['profile_region_age_s'] else None)


def score_event(rows, baseline, regions, threshold):
    event = baseline['event']
    t = np.array([float(r['t']) for r in rows])
    gate = np.array([r['gate_open']=='True' for r in rows])
    target = np.where((t>=event['t'])[:,None],event['after'],event['before'])
    delta = np.asarray(event['after'][:2])-np.asarray(event['before'][:2])
    mass_before = event.get('mass_before',event.get('m_before'))
    mass_after = event.get('mass_after',event.get('m_after'))
    is_load = mass_before!=mass_after
    initial = baseline['runtime']['initial']['integral']['theta']
    event_score = prior.score_event(rows,target,gate,t,event['t'],threshold,delta!=0,delta,np.asarray(initial),METHOD,is_load)
    pre_index = np.flatnonzero(t<event['t'])[-1]
    conditional = lambda row:[float(row['profile_conditional_sigma_'+channel]) for channel in ('cf','cr')]
    evidence = diagnostic_regions(rows,regions,t,event)
    sustained = event_score['sustained_until_end']
    clock = dict(exposure_met=event_score['post_event_gate_open_s']>=threshold['max_gate_open_s'],
                 passed_wall_10s=bool(sustained and sustained['confirmation_wall_s']<=threshold['max_gate_open_s']),
                 at_10s_gate_open=at_gate_time(rows,event,threshold))
    return dict(profile=event_score,regressions=baseline['methods'],event=event,exposure=clock,
                conditional_scales=dict(initial=conditional(rows[0]),pre_event=conditional(rows[pre_index]),
                                        final=conditional(rows[-1])), stored_evidence=evidence)


def score_arm(folder, case, policy, base):
    seal = prior.read_json(folder/'capture-seal.json')
    config, dataset, source = map(Path,(seal['config'],seal['data'],seal['source']))
    rows, regions = linked_trace(folder,source)
    thresholds = base['thresholds']
    if policy=='regression':
        spec = next(item for item in base['cases'] if item['name']==case)
        baseline = prior.score(source,dataset,config,spec,thresholds)
        if 'straight_window' in spec:
            gt = prior.table(dataset/(case+'-gt.csv'))
            with patch.object(prior,'METHODS',(METHOD,)):
                own = prior.score_straight(rows,gt,spec['straight_window'],thresholds,'steering_taper_s' in spec)
            return dict(case=case,policy=policy,profile=own,regressions=baseline['straight'],path=str(folder)), None
    else:
        spec = next(item for item in base['cases'] if item['name']=='ac07_load300')
        plant = dict(spec,seed=case['seed'],event=[case['load_at_s'],*spec['event'][1:]])
        baseline = paired.score_load(source,dataset,config,plant,policy,thresholds)
    result = score_event(rows,baseline,regions,thresholds)
    return dict(case=case,policy=policy,path=str(folder),**result), baseline['event']
