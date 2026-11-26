"""Frozen force/state-B guard development, heldout and faults. Truth scorer only."""
import argparse
from collections import Counter
import csv
from dataclasses import asdict,replace
import hashlib
import json
from math import degrees,radians,sqrt
from pathlib import Path
import shutil
from time import perf_counter
from zipfile import ZipFile
from unittest.mock import patch

import numpy as np
import yaml

from .bank_m3_study import ROOT,contracts,inputs,dump,sha,write_rows,error
from .bank_m3_io import scoring_references
from .force_balance_study import rear_evidence,modify
from .force_balance_validation import latest_sim,CASES
from vde.backend_contract import ParameterSnapshot
from vde.bias_removal import Signal
from vde.force_state_guard import ForceGuardConfig,GuardedForceBackend,LongitudinalGuardEvidence

RESEARCH=Path(__file__).resolve().parents[1]
OUT=RESEARCH/'.internal-reports/force-state-guard'
REPORT=ROOT/'.internal-reports/2026-11-18-force-state-guard'
DEV=ROOT/'data/adaptive-m3-research/.internal-reports/adaptive-backend/development-final'
FIELDS=('vy','beta','yaw','bank','gravity','ay_bias','yaw_bias','ax_bias','ay_corr','specific_ay','regression_vy')
CANDIDATES=dict(guard15=ForceGuardConfig(median_span_s=.15),guard25=ForceGuardConfig(),guard35=ForceGuardConfig(median_span_s=.35))
MATRIX=dict(flat=CASES['flat_sine'],bank_pos=CASES['bank_sine_pos'],bank_neg=CASES['bank_sine_neg'],
    bank_smooth=dict(CASES['bank_sine_pos'],smooth=2.),cf_drop=CASES['cf_drop20'],cr_drop=dict(CASES['flat_sine'],cr=.6),
    cr_interior=dict(CASES['flat_sine'],cr=.75),iz_high=dict(CASES['flat_sine'],inertia_scale=1.2),
    iz_low=dict(CASES['flat_sine'],inertia_scale=.8),iz_interior=dict(CASES['flat_sine'],inertia_scale=1.1),
    joint_mismatch=dict(CASES['flat_sine'],cr=.75,inertia_scale=1.2),bank_cf=CASES['bank_cf_drop'],
    bank_launch=dict(CASES['bank_sine_pos'],event=5.),accelerating_bank=CASES['ramp_bank_pos'],
    held_turn_flat=dict(CASES['flat_sine'],held_turn=True),held_turn_cr=dict(CASES['flat_sine'],held_turn=True,cr=.6),
    held_turn_iz=dict(CASES['flat_sine'],held_turn=True,inertia_scale=1.2))
FAULTS=('missing_longitudinal','wrong_long_clock','wrong_long_grade','long_expire','revoke','missing_level',
        'missing_projection','missing_noise','missing_rear','wrong_rear','rear_expire','missing_ax','hold_ax50',
        'hold_imu50','m3_reset','gyro_spike','hidden_bias','hidden_roll','hidden_ax_bias',
        'speed_wrong_clock','speed_expire','speed_correlated')


def snapshot(settings,sample,until):
    p=settings.nominal
    return ParameterSnapshot(sample.raw.frame_id,sample.m3_epoch,'research-bank-clock','M6.nominal_only',0,
        sample.raw.frame_id.cycle_id,(p.cf_n_per_rad/p.mass_kg,p.cr_n_per_rad/p.mass_kg),p.inertia_kgm2/p.mass_kg,
        sample.raw.t,until,'nominal_readonly_no_M5_M6')


def base_row(sample,base):
    valid=base.valid;raw=sample.raw
    r=dict(t=raw.t,session=raw.frame_id.session_id,sensor_epoch=raw.frame_id.sensor_epoch,cycle=raw.frame_id.cycle_id,
        m3_epoch=sample.m3_epoch,clock_id='research-bank-clock',reason=base.reason,base_reason=base.reason,
        ay_source_t=raw.ay.source_t,r_source_t=raw.ego.r.source_t,ax_source_t=raw.ax.source_t,speed_source_t=raw.ego.v.source_t,
        raw_ay=raw.ay.value,raw_ax=raw.ax.value,state=base.state,covariance=base.covariance,
        information_t=base.information_t,valid_until_t=base.valid_until_t,parameter_version_used=0,
        road_reason='',closure_reason='',closure_residual=None,closure_budget=None,closure_support=None,
        road_variation=None,detected_t=None)
    vals=dict(vy=base.vy_mps,beta=base.beta_rad,yaw=base.yaw_rate_radps,bank=base.bank_rad,gravity=base.gravity_mps2,
        ay_bias=base.ay_bias.value if base.ay_bias else None,yaw_bias=base.gyro_bias.value if base.gyro_bias else None,
        ax_bias=None,ay_corr=base.corrected_ay.signal.value if base.corrected_ay else None,
        specific_ay=raw.ay.value-base.ay_bias.value if base.ay_bias and raw.ay.valid else None,regression_vy=base.vy_mps)
    for f in FIELDS:
        ok=valid and vals[f] is not None
        variance=base.covariance[0][0] if ok and f=='vy' else (base.corrected_ay_variance if f=='ay_corr' and ok else None)
        r.update({f:vals[f] if ok else None,f+'_valid':ok,f+'_variance':variance,
            f+'_reason':base.reason,f+'_source_t':raw.ay.source_t if f=='ay_corr' and ok else raw.t if ok else None,
            f+'_information_t':base.corrected_ay.correction.information_t if f=='ay_corr' and ok else base.information_t if ok else None,
            f+'_valid_until_t':base.valid_until_t if ok else None})
    r['evidence_id']=None
    return r


def capture(folder,name,dataset,profiles,*,fault=None):
    folder.mkdir(parents=True,exist_ok=False)
    settings,samples=inputs(dataset,name);samples=modify(samples,fault)
    if fault in ('missing_ax','hold_ax50','hidden_ax_bias'):
        modified=[];held=None
        for sample in samples:
            raw=sample.raw
            if fault=='missing_ax' and raw.t>=18.:sample=replace(sample,raw=replace(raw,ax=Signal(None,False,raw.ax.source_t)))
            if fault=='hidden_ax_bias' and raw.t>=18.:sample=replace(sample,raw=replace(raw,ax=replace(raw.ax,value=raw.ax.value+.08)))
            if fault=='hold_ax50':
                if raw.frame_id.cycle_id%2==0:held=raw.ax
                sample=replace(sample,raw=replace(raw,ax=held))
            modified.append(sample)
        samples=modified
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
    rows={p:[] for p in profiles};baseline=[];provenance={};certificates={};timing={};first=True
    for profile,config in profiles.items():
        backend=GuardedForceBackend(settings,speed,config=config);parameters=None;revoked=False;elapsed=[]
        for sample in samples:
            if parameters is None or parameters.m3_epoch!=sample.m3_epoch:parameters=snapshot(settings,sample,until)
            if fault=='revoke' and sample.raw.t>=18. and not revoked:
                backend.revoke_calibration('acquisition:service');revoked=True
            start=perf_counter();frame=backend.step(sample,clock_id='research-bank-clock',parameters=parameters,**evidence)
            elapsed.append((perf_counter()-start)*1000)
            e=frame.estimate;r=base_row(sample,frame.base)
            if first:baseline.append(r.copy())
            payload={f:getattr(e,f).evidence for f in FIELDS}
            ph=hashlib.sha256(json.dumps(payload,sort_keys=True).encode()).hexdigest();provenance[ph]=payload
            r.update(reason=e.reason,road_reason=frame.road_reason,closure_reason=frame.closure_reason,
                closure_residual=frame.closure_residual,closure_budget=frame.closure_budget,closure_support=frame.closure_support,
                road_variation=frame.road_variation,detected_t=frame.detected_t,evidence_id=ph,
                information_t=e.vy.information_t,valid_until_t=e.vy.valid_until_t)
            for f in FIELDS:
                ch=getattr(e,f);r.update({f:ch.value,f+'_valid':ch.valid,f+'_variance':ch.variance,f+'_reason':ch.reason,
                    f+'_source_t':ch.source_t,f+'_information_t':ch.information_t,f+'_valid_until_t':ch.valid_until_t})
            if frame.ax_certificate is not None:certificates[profile]=asdict(frame.ax_certificate)
            rows[profile].append(r)
        timing[profile]=dict(zip(('p50','p95','p99','max'),map(float,np.percentile(elapsed,[50,95,99,100]))))
        first=False
    rows={'baseline':baseline,**rows}
    for profile,capture_rows in rows.items():write_rows(folder/(profile+'.csv'),capture_rows)
    dump(folder/'metadata.json',dict(name=name,fault=fault,settings=settings.as_dict(),configs={p:asdict(c) for p,c in profiles.items()},
        input_sha256=hashlib.sha256(json.dumps([asdict(s) for s in samples],sort_keys=True).encode()).hexdigest(),
        contracts={k:asdict(v) if v is not None else None for k,v in dict(startup=speed,**evidence).items()},
        ax_certificates=certificates,provenance=provenance,timing_ms=timing,
        sources={str(p):sha(p) for p in (RESEARCH/'vde').glob('*.py')},
        parameter_policy='read-only version0 nominal; no M5/M6 or adaptive execution',
        guard_scope='conditional consistency witness; not parameter identification or iid confidence'))
    return rows


def metric(rows,refs,start,end=float('inf')):
    pairs=[(r,f) for r,f in zip(rows,refs) if start<=r['t']<end]
    out=dict(frames=len(pairs),reasons=dict(Counter(r['reason'] for r,f in pairs)))
    for key,target,angle,limit in (('vy','vy_ref',False,None),('beta','beta_ref',True,.3),('bank','bank_ref',True,.5),('ay_corr','ay_ref',False,.15)):
        es=[degrees(r[key]-float(f[target])) if angle else r[key]-float(f[target]) for r,f in pairs if r[key+'_valid']]
        out[key]=dict(error=error(es),coverage=len(es)/len(pairs) if pairs else None,
            false_valid=sum(abs(e)>limit for e in es) if limit else None)
    return out


def common(a,b,refs,start,end=float('inf')):
    out={}
    for key,target,angle in (('vy','vy_ref',False),('beta','beta_ref',True),('bank','bank_ref',True),('ay_corr','ay_ref',False)):
        pairs=[(x,y,f) for x,y,f in zip(a,b,refs) if start<=x['t']<end and x[key+'_valid'] and y[key+'_valid']]
        def err(i):return error([degrees(row[i][key]-float(row[2][target])) if angle else row[i][key]-float(row[2][target]) for row in pairs])
        out[key]=dict(n=len(pairs),baseline=err(0),candidate=err(1))
    return out


def run_case(folder,name,dataset,spec,profiles,*,fault=None):
    captures=capture(folder,name,dataset,profiles,fault=fault)
    # GT/reference first enters AFTER all runtime traces are complete.
    refs=scoring_references(dataset,name)
    assert all(len(r)==len(refs) and all(row['t']==float(f['t']) for row,f in zip(r,refs)) for r in captures.values())
    event=spec.get('event',18.);changed=any(spec.get(k,d)!=d for k,d in (('bank',0.),('cf',1.),('cr',1.),('inertia_scale',1.),('grade',0.)))
    start=event+2 if changed or fault else 12.
    windows=dict(stable=(start,float('inf')),transition=(event,event+2+spec.get('smooth',0.)),all=(0.,float('inf')))
    result=dict(spec=spec,fault=fault,profiles={p:{w:metric(rows,refs,*limits) for w,limits in windows.items()} for p,rows in captures.items()},
        common={p:{w:common(captures['baseline'],rows,refs,*limits) for w,limits in windows.items()} for p,rows in captures.items() if p!='baseline'})
    dump(folder/'results.json',result)
    print(name,fault,{p:dict(beta=r['stable']['beta']['error']['rmse'],coverage=r['stable']['beta']['coverage'],ay_cov=r['stable']['ay_corr']['coverage']) for p,r in result['profiles'].items()},flush=True)
    return result


def generate(folder,name,seed,spec):
    upstream=ROOT/'script/sim/configs';cfgdir=folder/'configs'/name;cfgdir.mkdir(parents=True,exist_ok=False)
    shutil.copy2(upstream/'vehicle-true.csv',cfgdir/'vehicle-true.csv')
    kind='step_steer' if spec.get('held_turn') else 'circle' if spec.get('circle') else 'straight' if spec['ramp'] else 'sine_sweep'
    config=yaml.safe_load((upstream/(kind+'.yaml')).read_text(encoding='utf-8'))
    config.update(seed=seed,duration_s=spec['duration'])
    config['scenario'].update(v_start_kmh=0. if spec['ramp'] else 54.,v_end_kmh=100. if spec['ramp'] else 54.,standstill_s=5.)
    if kind=='sine_sweep':config['scenario'].update(t_start=spec['steer'],ay_target=2.5,f_start_hz=.2,f_end_hz=.8)
    if kind=='step_steer':config['scenario'].update(t_start=spec['steer'],ay_target=2.5,rate_degs=100.,hold_s=40.)
    if kind=='circle':config['scenario'].update(radius_m=100.)
    header=(upstream/'straight-disturbance.csv').read_text().splitlines()[0]
    rows=['0,0,0,0.3,0.02,0.05,1,1,0,0']
    event=spec['event'];bank=spec.get('bank',0.);cr=spec.get('cr',1.);cf=spec.get('cf',1.);grade=spec.get('grade',0.)
    if 'smooth' in spec:
        count=round(spec['smooth']/.01)
        for k in range(count+1):rows.append(f'{event+.01*k:.2f},{bank*k/count:.9f},{grade},0.3,0.02,0.05,{cf},{cr},0,0')
    elif bank or cr!=1 or cf!=1 or grade:rows.append(f'{event},{bank},{grade},0.3,0.02,0.05,{cf},{cr},0,0')
    (cfgdir/(name+'-disturbance.csv')).write_text(header+'\n'+'\n'.join(rows)+'\n')
    if 'inertia_scale' in spec:
        vehicle=cfgdir/'vehicle-true.csv'
        with vehicle.open(newline='',encoding='utf-8') as f:reader=csv.DictReader(f);fields=reader.fieldnames;values=list(reader)
        for row in values:
            if row['parameter']=='Iz':row['value']=str(float(row['value'])*spec['inertia_scale'])
        with vehicle.open('w',newline='',encoding='utf-8') as f:writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(values)
    path=cfgdir/(name+'.yaml');path.write_text(yaml.safe_dump(config,sort_keys=False),encoding='utf-8')
    run=latest_sim()
    if spec.get('held_turn'):
        import script.sim.run as run_module
        from script.sim.scenarios import DriverInput
        original_driver=run_module.driver_input
        def acquisition_driver(config,vehicle,state):
            if state.t<config.scenario.standstill_s:return DriverInput(delta_sw_cmd=0.,v_target=0.)
            return original_driver(config,vehicle,state)
        # Generator-only acquisition plan: original step preset divides by zero
        # at zero target speed. Plant, sensors and the moving driver stay native.
        with patch.object(run_module,'driver_input',acquisition_driver):paths=run(path,folder/'datasets')
    else:paths=run(path,folder/'datasets')
    return dict(seed=seed,spec=spec,files={p.name:sha(p) for p in paths},config=sha(path),
        driver_scope='explicit stationary acquisition prefix then native moving driver' if spec.get('held_turn') else 'native preset')


def freeze(folder):
    folder.mkdir(parents=True,exist_ok=False)
    sources=[p for d in ('vde','benchmarks','tests') for p in (RESEARCH/d).glob('*.py')]+list((ROOT/'script/sim').rglob('*.py'))+[REPORT/'protocol-initial.json']
    dump(folder/'source-freeze.json',{str(p):sha(p) for p in sources})
    with ZipFile(folder/'source-freeze.zip','x') as z:
        for k,p in enumerate(sources):z.write(p,f'{k:03d}-{p.name}')


def dev(shard):
    names=('flat_sine','bank_sine_pos','cf_drop20','rear_drop40')
    tasks=[(scenario+'-s6101',DEV/'datasets'/(scenario+'-s6101'),
        json.loads((DEV/'datasets-manifest.json').read_text())[scenario+'-s6101']['spec']) for scenario in names]
    manifest=json.loads((OUT/'development/datasets-manifest.json').read_text())
    tasks.extend((name,OUT/'development/datasets'/name,r['spec']) for name,r in manifest.items())
    for i,(name,dataset,spec) in enumerate(tasks):
        if i%2==shard:run_case(OUT/'development/captures'/name,name,dataset,spec,CANDIDATES)


def select():
    records={p:[] for p in CANDIDATES}
    for path in sorted((OUT/'development/captures').glob('*/results.json')):
        r=json.loads(path.read_text());spec=r['spec']
        nominal=spec.get('cr',1.)==1 and spec.get('inertia_scale',1.)==1
        for p in CANDIDATES:
            s=r['profiles'][p]['stable'];records[p].append(dict(case=path.parent.name,nominal=nominal,
                beta=s['beta'],ay=s['ay_corr'],base_beta=r['profiles']['baseline']['stable']['beta'],
                transition_ay=r['profiles'][p]['transition']['ay_corr']))
    assert all(len(rs)==15 for rs in records.values())
    def key(p):
        rs=records[p];nom=[r for r in rs if r['nominal']];mismatch=[r for r in rs if not r['nominal']]
        nominal_fail=sum(r['beta']['coverage']<.8 or r['ay']['coverage']<.8 or r['beta']['error']['rmse'] is None or r['beta']['error']['rmse']>.3 for r in nom)
        false=sum(r['beta']['false_valid']+r['ay']['false_valid'] for r in mismatch)
        trans=sum(r['transition_ay']['false_valid'] for r in nom)
        coverage=sum(r['beta']['coverage']+r['ay']['coverage'] for r in nom)
        return nominal_fail,false,trans,-coverage,p
    selected=min(CANDIDATES,key=key)
    dump(OUT/'selection.json',dict(selected=selected,config=asdict(CANDIDATES[selected]),records=records,
        rule='Min nominal stable coverage/accuracy failures, then mismatch beta+ay false-valid count, then nominal transition ay false-valid, then maximize nominal coverage. No heldout tuning.'))
    print('Selected',selected,{p:key(p) for p in CANDIDATES},flush=True)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('phase',choices=('init','dev','dev-extra','select','generate','heldout','negative'))
    parser.add_argument('--shard',type=int,choices=(0,1),default=0);args=parser.parse_args()
    if args.phase=='init':
        freeze(OUT/'development');manifest={}
        for case in ('iz_high','iz_low','bank_smooth','bank_launch','circle_flat','circle_cr','circle_iz','joint_mismatch'):
            spec=MATRIX[case] if case in MATRIX else dict(MATRIX['flat'],circle=True,
                **({'cr':.6} if case=='circle_cr' else {'inertia_scale':1.2} if case=='circle_iz' else {}))
            name=case+'-s7101';manifest[name]=generate(OUT/'development',name,7101,spec)
        dump(OUT/'development/datasets-manifest.json',manifest)
    elif args.phase=='dev':dev(args.shard)
    elif args.phase=='dev-extra':
        folder=OUT/'development-acquisition';freeze(folder);manifest={}
        for case in ('held_turn_flat','held_turn_cr','held_turn_iz'):
            name=case+'-s7101';manifest[name]=generate(folder,name,7101,MATRIX[case])
        dump(folder/'datasets-manifest.json',manifest)
        for name,r in manifest.items():run_case(OUT/'development/captures'/name,name,folder/'datasets'/name,r['spec'],CANDIDATES)
    elif args.phase=='select':select()
    elif args.phase=='generate':
        assert (OUT/'selection-final.json').exists();freeze(OUT/'heldout');manifest={}
        for seed in (7201,7202,7203):
            for case,spec in MATRIX.items():
                name=f'{case}-s{seed}';manifest[name]=dict(generate(OUT/'heldout',name,seed,spec),scenario=case)
        dump(OUT/'heldout/datasets-manifest.json',manifest)
        dump(OUT/'heldout/selection-pin.json',dict(sha256=sha(OUT/'selection-final.json')))
        print('Generated',len(manifest),'datasets',flush=True)
    else:
        choice=json.loads((OUT/'selection-final.json').read_text());cfg=ForceGuardConfig(**choice['config']);profiles={'guarded':cfg}
        if args.phase=='heldout':
            for i,(name,r) in enumerate(json.loads((OUT/'heldout/datasets-manifest.json').read_text()).items()):
                if i%2==args.shard:run_case(OUT/'heldout/captures'/name,name,OUT/'heldout/datasets'/name,r['spec'],profiles)
        else:
            name='flat-s7201'
            for i,fault in enumerate(FAULTS):
                if i%2==args.shard:run_case(OUT/'negative/captures'/fault,name,OUT/'heldout/datasets'/name,MATRIX['flat'],profiles,fault=fault)
            for i,(case,spec) in enumerate(dict(grade_hidden=dict(MATRIX['flat'],grade=3.),bank_cr=dict(MATRIX['bank_pos'],cr=.6),
                    cr_outside=dict(MATRIX['flat'],cr=.4)).items()):
                if i%2!=args.shard:continue
                r=generate(OUT/'negative',case,7301,spec)
                dump(OUT/'negative'/f'{case}-manifest.json',r)
                run_case(OUT/'negative/captures'/case,case,OUT/'negative/datasets'/case,spec,profiles)


if __name__=='__main__':main()
