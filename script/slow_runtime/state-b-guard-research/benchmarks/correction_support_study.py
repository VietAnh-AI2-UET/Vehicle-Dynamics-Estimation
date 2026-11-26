"""Current state and historical AY lanes. No references before capture."""
import argparse
from collections import Counter
from dataclasses import asdict,replace
import hashlib
import json
from math import sqrt
from pathlib import Path
from time import perf_counter
from zipfile import ZipFile

import numpy as np

from . import force_guard_study as old
from .bank_m3_study import ROOT,contracts,inputs,dump,sha,write_rows,error
from .bank_m3_io import scoring_references
from .force_balance_study import rear_evidence,modify
from vde.bias_removal import Signal
from vde.force_state_guard import ForceGuardConfig,GuardedForceBackend,LongitudinalGuardEvidence
from vde.force_support_backend import DeliveryConfig,SourceSupportedForceBackend

RESEARCH=Path(__file__).resolve().parents[1]
OUT=RESEARCH/'.internal-reports/correction-support'
REPORT=ROOT/'.internal-reports/2026-11-18-m3-correction-support'
CANDIDATES=dict(lag40=DeliveryConfig(.4,15),lag70=DeliveryConfig(.7,20),lag100=DeliveryConfig(1.,30))
CFG=ForceGuardConfig(median_span_s=.15)
DEV=ROOT/'data/adaptive-m3-research/.internal-reports/adaptive-backend/development-final'
DEV_NATIVE=old.OUT
MATRIX=dict(old.MATRIX)
MATRIX.update(flat50=dict(old.MATRIX['flat'],rate='hold_imu50'),bank50=dict(old.MATRIX['bank_pos'],rate='hold_imu50'),
    smooth50=dict(old.MATRIX['bank_smooth'],rate='hold_imu50'),ramp50=dict(old.MATRIX['accelerating_bank'],rate='hold_imu50'),
    bank_fast=dict(old.MATRIX['bank_pos'],smooth=.3),bank_slow=dict(old.MATRIX['bank_pos'],smooth=6.))
FAULTS=('missing_longitudinal','wrong_long_clock','wrong_long_grade','long_expire','revoke','missing_level',
    'missing_projection','missing_noise','missing_rear','wrong_rear','rear_expire','missing_ax','hold_ax50','hold_imu50',
    'hold_ay50','hold_r50','m3_reset','gyro_spike','hidden_bias','hidden_roll','hidden_ax_bias',
    'speed_wrong_clock','speed_expire','speed_correlated','gap_imu40','source_relabel','future_source','late_road_step')


def stream(samples,fault):
    basic=fault if fault not in ('hold_r50','gap_imu40','source_relabel','future_source','late_road_step') else None
    samples=modify(samples,basic);out=[];held=None
    for s in samples:
        raw=s.raw;k=raw.frame_id.cycle_id;t=raw.t
        if fault=='hold_r50':
            if k%2==0:held=raw.ego.r
            s=replace(s,raw=replace(raw,ego=replace(raw.ego,r=held)))
        if fault=='missing_ax' and t>=18.:s=replace(s,raw=replace(raw,ax=Signal(None,False,raw.ax.source_t)))
        if fault=='hidden_ax_bias' and t>=18.:s=replace(s,raw=replace(raw,ax=replace(raw.ax,value=raw.ax.value+.08)))
        if fault=='hold_ax50':
            if k%2==0:held=raw.ax
            s=replace(s,raw=replace(raw,ax=held))
        if fault=='gap_imu40' and 18.<=t<18.04:
            s=replace(s,raw=replace(raw,ay=Signal(None,False,raw.ay.source_t),ego=replace(raw.ego,r=Signal(None,False,raw.ego.r.source_t))))
        if fault=='source_relabel' and t>=18.:
            s=replace(s,raw=replace(raw,ay=replace(raw.ay,source_t=raw.ay.source_t-.005)))
        if fault=='future_source' and t>=18.:
            s=replace(s,raw=replace(raw,ay=replace(raw.ay,source_t=raw.ay.source_t+.01)))
        if fault=='late_road_step' and t>=18.:
            # Ego-only unannounced offset, not a physically complete road plant.
            s=replace(s,raw=replace(raw,ay=replace(raw.ay,value=raw.ay.value+.12)))
        out.append(s)
    return out


def public_row(s,frame,estimate):
    base=frame.base if hasattr(frame,'base') else frame.guarded.base
    r=old.base_row(s,base)
    for f in old.FIELDS:
        ch=getattr(estimate,f);r.update({f:ch.value,f+'_valid':ch.valid,f+'_variance':ch.variance,f+'_reason':ch.reason,
            f+'_source_t':ch.source_t,f+'_information_t':ch.information_t,f+'_valid_until_t':ch.valid_until_t})
    guarded=frame if hasattr(frame,'base') else frame.guarded
    r.update(reason=estimate.reason,road_reason=guarded.road_reason,closure_reason=guarded.closure_reason,
        closure_residual=guarded.closure_residual,closure_budget=guarded.closure_budget,
        closure_support=guarded.closure_support,road_variation=guarded.road_variation,detected_t=guarded.detected_t,
        channel_evidence={f:getattr(estimate,f).evidence for f in old.FIELDS},
        road_source_count=getattr(frame,'road_source_count',None),road_source_span_s=getattr(frame,'road_source_span_s',None))
    return r


def packet_row(p,release):
    return dict(target_session=p.target_frame_id.session_id,target_sensor_epoch=p.target_frame_id.sensor_epoch,
        target_cycle=p.target_frame_id.cycle_id,target_m3_epoch=p.m3_epoch,clock_id=p.clock_id,
        target_t=p.target_t,source_t=p.source_t,information_t=p.information_t,
        target_state_information_t=p.target_state_information_t,target_state_valid_until_t=p.target_state_valid_until_t,
        available_t=p.available_t,release_cycle=release.raw.frame_id.cycle_id,validation_start_t=p.validation_start_t,
        validation_end_t=p.validation_end_t,expires_t=p.expires_t,value=p.value,variance=p.variance,
        correction_covariance=p.correction_covariance,valid=p.valid,reason=p.reason,parameter_version=p.parameter_version,
        evidence=p.evidence,validity_scope=p.validity_scope,calibration_id=p.calibration_id)


def capture(folder,name,dataset,configs,*,fault=None):
    folder.mkdir(parents=True,exist_ok=False)
    settings,samples=inputs(dataset,name);samples=stream(samples,fault)
    until=samples[-1].raw.t;speed,pad,imu,projection=contracts(samples[0],until)
    if fault=='speed_wrong_clock':speed=replace(speed,binding=replace(speed.binding,clock_id='wrong'))
    if fault=='speed_expire':speed=replace(speed,valid_until_t=18.)
    if fault=='speed_correlated':speed=replace(speed,correlation_bound=.2)
    long=LongitudinalGuardEvidence(speed.binding,0.,until,True,.05**2,'white_distinct_source_times',.003,
        'acquisition-plan:flat-grade-pitch;reviewed-A:white-ax-noise;finite-bias-stability')
    rear=rear_evidence(samples[0],until,settings.nominal)
    if fault=='missing_longitudinal':long=None
    if fault=='wrong_long_clock':long=replace(long,binding=replace(long.binding,clock_id='wrong'))
    if fault=='wrong_long_grade':long=replace(long,flat_grade_pitch_confirmed=False)
    if fault=='long_expire':long=replace(long,valid_until_t=18.)
    if fault=='missing_level':pad=None
    if fault=='missing_noise':imu=None
    if fault=='missing_projection':projection=None
    if fault=='missing_rear':rear=None
    if fault=='wrong_rear':rear=replace(rear,nominal_signature=(999.,)*5)
    if fault=='rear_expire':rear=replace(rear,valid_until_t=18.)
    evidence=dict(level_evidence=pad,imu_noise=imu,projection=projection,rear_model=rear,longitudinal=long)
    lives={};packets={};metadata={};base_rows=None
    for profile,config in {'legacy':None,**configs}.items():
        backend=(GuardedForceBackend(settings,speed,config=CFG) if config is None else
                 SourceSupportedForceBackend(settings,speed,config=CFG,delivery=config))
        rows=[];ps=[];drops=[];elapsed=[];parameters=None;revoked=False;newbase=[]
        for s in samples:
            if parameters is None or parameters.m3_epoch!=s.m3_epoch:parameters=old.snapshot(settings,s,until)
            if fault=='revoke' and s.raw.t>=18 and not revoked:
                backend.revoke_calibration('acquisition:service');revoked=True
            begin=perf_counter();frame=backend.step(s,clock_id='research-bank-clock',parameters=parameters,**evidence)
            elapsed.append((perf_counter()-begin)*1000)
            e=frame.estimate;rows.append(public_row(s,frame,e))
            base=frame.base if config is None else frame.guarded.base
            newbase.append((base.state,base.covariance))
            if config is not None:
                if frame.historical is not None:ps.append(packet_row(frame.historical,s))
                drops.extend(dict(frame=asdict(fid),m3_epoch=epoch,clock_id=clock,t=t) for fid,epoch,clock,t in frame.discarded)
        if base_rows is None:base_rows=newbase
        else:assert newbase==base_rows,'Support/delivery must not mutate original filter mean/covariance'
        write_rows(folder/(profile+'-live.csv'),rows)
        if config is not None and ps:write_rows(folder/(profile+'-packets.csv'),ps)
        lives[profile]=rows;packets[profile]=ps
        metadata[profile]=dict(config=asdict(config) if config is not None else None,discarded=drops,
            ax_certificate=asdict(backend.ax_certificate) if backend.ax_certificate else None,
            tail_targets=[dict(t=c.target_t,frame=asdict(c.frame_id),reason='future_validation_unavailable_at_stream_end') for c in backend.validator.pending] if config else [],
            timing_ms=dict(zip(('p50','p95','max'),map(float,np.percentile(elapsed,[50,95,100])))))
    dump(folder/'metadata.json',dict(name=name,fault=fault,profiles=metadata,settings=settings.as_dict(),
        input_sha256=hashlib.sha256(json.dumps([asdict(s) for s in samples],sort_keys=True).encode()).hexdigest(),
        evidence={k:asdict(v) if v is not None else None for k,v in dict(speed=speed,**evidence).items()},
        source_sha256={str(p):sha(p) for p in (RESEARCH/'vde').glob('*.py')},
        scope='Current ay_corr/bank/gravity unknown. Separate historical lane; no M5/M6, parameter update or GT input.'))
    return lives,packets


def delayed_metrics(rows,refs,start,end=float('inf'),last_t=None,lag=0.):
    by_t={r['target_t']:r for r in rows};targets=[f for f in refs if start<=float(f['t'])<end]
    available=[f for f in targets if float(f['t'])<=last_t-lag+1e-9]
    valid=[(by_t[float(f['t'])],f) for f in targets if float(f['t']) in by_t and by_t[float(f['t'])]['valid']]
    errors=[r['value']-float(f['ay_ref']) for r,f in valid]
    return dict(frames=len(targets),available_target_frames=len(available),valid=len(valid),
        coverage=len(valid)/len(targets) if targets else None,
        coverage_available_targets=len(valid)/len(available) if available else None,
        tail_censored=len(targets)-len(available),error=error(errors),false_valid=sum(abs(e)>.15 for e in errors),
        latency_s=error([r['available_t']-r['target_t'] for r,f in valid]),
        source_age_max=max((r['available_t']-r['source_t'] for r,f in valid),default=None))


def packet_common(legacy,packets,refs,start,end=float('inf')):
    by_t={p['target_t']:p for p in packets};pairs=[(r,by_t[r['t']],f) for r,f in zip(legacy,refs)
        if start<=r['t']<end and r['ay_corr_valid'] and r['t'] in by_t and by_t[r['t']]['valid']]
    return dict(n=len(pairs),baseline=error([r['ay_corr']-float(f['ay_ref']) for r,p,f in pairs]),
        candidate=error([p['value']-float(f['ay_ref']) for r,p,f in pairs]),
        WRONG_available_time_alignment_error=error([p['value']-float(refs[round(p['available_t']/.01)]['ay_ref']) for r,p,f in pairs]))


def run_case(folder,name,dataset,spec,configs,*,fault=None):
    fault=fault or spec.get('rate')
    live,packets=capture(folder,name,dataset,configs,fault=fault)
    refs=scoring_references(dataset,name)  # FIRST reference read, after ALL captures.
    assert all(len(rows)==len(refs) and all(r['t']==float(f['t']) for r,f in zip(rows,refs)) for rows in live.values())
    changed=any(spec.get(k,v)!=v for k,v in (('bank',0.),('cf',1.),('cr',1.),('inertia_scale',1.)))
    event=spec.get('event',18.);start=event+2 if changed or fault and fault!='hold_imu50' else 12.
    windows=dict(stable=(start,float('inf')),transition=(event,event+2+spec.get('smooth',0.)),all=(0.,float('inf')))
    result=dict(spec=spec,fault=fault,live={p:{w:old.metric(rows,refs,*lim) for w,lim in windows.items()} for p,rows in live.items()},
        delayed={p:{w:delayed_metrics(packets[p],refs,*lim,last_t=float(refs[-1]['t']),lag=cfg.lag_s) for w,lim in windows.items()} for p,cfg in configs.items()},
        common={p:{w:packet_common(live['legacy'],packets[p],refs,*lim) for w,lim in windows.items()} for p in configs})
    dump(folder/'results.json',result)
    print(name,fault,{p:dict(state_cov=result['live'][p]['stable']['beta']['coverage'],
        ay=result['delayed'][p]['stable']['error']['rmse'],ay_cov=result['delayed'][p]['stable']['coverage']) for p in configs},flush=True)
    return result


def freeze(folder):
    folder.mkdir(parents=True,exist_ok=False)
    files=[p for d in ('vde','benchmarks','tests') for p in (RESEARCH/d).glob('*.py')]+list((ROOT/'script/sim').rglob('*.py'))
    files+=[REPORT/'protocol-initial.json',REPORT/'candidates-declared.json']
    dump(folder/'source-freeze.json',{str(p):sha(p) for p in files})
    with ZipFile(folder/'source-freeze.zip','x') as z:
        for k,p in enumerate(files):z.write(p,f'{k:03d}-{p.name}')


def dev(shard):
    tasks=[]
    for case in ('flat_sine','bank_sine_pos','cf_drop20','rear_drop40'):
        name=case+'-s6101';spec=json.loads((DEV/'datasets-manifest.json').read_text())[name]['spec']
        tasks.append((name,DEV/'datasets'/name,spec,None))
        if case in ('flat_sine','bank_sine_pos'):tasks.append((name,DEV/'datasets'/name,spec,'hold_imu50'))
    for case in ('bank_smooth','bank_launch'):
        name=case+'-s7101';spec=old.MATRIX[case]
        tasks.append((name,DEV_NATIVE/'development/datasets'/name,spec,None))
    name='held_turn_flat-s7101';tasks.append((name,DEV_NATIVE/'development-acquisition/datasets'/name,old.MATRIX['held_turn_flat'],None))
    for i,(name,dataset,spec,fault) in enumerate(tasks):
        if i%2==shard:run_case(OUT/'development/captures'/(name+('-50' if fault else '')),name,dataset,spec,CANDIDATES,fault=fault)


def select():
    records={p:[] for p in CANDIDATES}
    for file in sorted((OUT/'development/captures').glob('*/results.json')):
        r=json.loads(file.read_text());healthy=r['spec'].get('cr',1.)==1.
        for p in CANDIDATES:
            s=r['delayed'][p]['stable'];tr=r['delayed'][p]['transition'];v=r['live'][p]['stable']['beta']
            fail=healthy and (s['coverage']<.8 or s['error']['rmse'] is None or s['error']['rmse']>.15 or v['coverage']<.8)
            records[p].append(dict(case=file.parent.name,failed=bool(fail),healthy=healthy,stable=s,transition=tr,state=v))
    assert all(len(rs)==9 for rs in records.values())
    def key(p):
        rs=records[p];tr=[r['transition'] for r in rs if r['healthy'] and 'bank' in r['case']]
        count=sum(x['valid'] for x in tr);false=sum(x['false_valid'] for x in tr)
        rmse=sqrt(sum(x['valid']*x['error']['rmse']**2 for x in tr if x['valid'])/count) if count else float('inf')
        return (sum(r['failed'] for r in rs),false/count if count else float('inf'),rmse,-count,CANDIDATES[p].lag_s)
    picked=min(CANDIDATES,key=key)
    dump(OUT/'selection.json',dict(selected=picked,config=asdict(CANDIDATES[picked]),records=records,
        ranking={p:list(key(p)) for p in CANDIDATES},development_passed=not any(r['failed'] for r in records[picked])))
    print('Selected',picked,{p:key(p) for p in CANDIDATES},flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('phase',choices=('init','dev','select','generate','heldout','negative'))
    parser.add_argument('--shard',type=int,choices=(0,1),default=0);args=parser.parse_args()
    if args.phase=='init':freeze(OUT/'development')
    elif args.phase=='dev':dev(args.shard)
    elif args.phase=='select':select()
    elif args.phase=='generate':
        assert (OUT/'selection.json').exists();freeze(OUT/'heldout');manifest={}
        for seed in (7401,7402,7403):
            for case,spec in MATRIX.items():
                name=f'{case}-s{seed}';manifest[name]=dict(old.generate(OUT/'heldout',name,seed,spec),scenario=case)
        dump(OUT/'heldout/datasets-manifest.json',manifest)
        dump(OUT/'heldout/selection-pin.json',dict(sha256=sha(OUT/'selection.json')))
        print('Generated',len(manifest),'fresh datasets',flush=True)
    else:
        cfg=DeliveryConfig(**json.loads((OUT/'selection.json').read_text())['config']);configs={'supported':cfg}
        if args.phase=='heldout':
            for i,(name,r) in enumerate(json.loads((OUT/'heldout/datasets-manifest.json').read_text()).items()):
                if i%2==args.shard:run_case(OUT/'heldout/captures'/name,name,OUT/'heldout/datasets'/name,r['spec'],configs)
        else:
            name='flat-s7401'
            for i,fault in enumerate(FAULTS):
                if i%2==args.shard:run_case(OUT/'negative/captures'/fault,name,OUT/'heldout/datasets'/name,MATRIX['flat'],configs,fault=fault)
            for i,(case,spec) in enumerate(dict(grade_hidden=dict(MATRIX['flat'],grade=3.),bank_cr=dict(MATRIX['bank_pos'],cr=.6),cr_outside=dict(MATRIX['flat'],cr=.4)).items()):
                if i%2!=args.shard:continue
                rec=old.generate(OUT/'negative',case,7501,spec);dump(OUT/'negative'/(case+'-manifest.json'),rec)
                run_case(OUT/'negative/captures'/case,case,OUT/'negative/datasets'/case,spec,configs)


if __name__=='__main__':main()
