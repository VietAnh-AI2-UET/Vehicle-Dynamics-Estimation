"""Native paired controls and simulation point estimates; GT after capture."""
import argparse,csv,hashlib,json
from collections import Counter
from dataclasses import asdict,replace
from math import atan,asin,degrees,isfinite
from pathlib import Path
from zipfile import ZipFile
import numpy as np

from .bank_m3_study import ROOT,contracts,inputs,dump,sha,write_rows,error
from .bank_m3_io import scoring_references
from .force_balance_study import rear_evidence
from .force_guard_study import generate as native_generate,snapshot
from .correction_support_study import stream
from .simulation_estimates_io import SimulationInput,read_inputs
from vde.bias_removal import Signal
from vde.force_balance_m3 import ForceBalanceM3Runtime
from vde.simulation_estimates import SimulationStateBackend,ScalarNoiseEvidence
from vde.simulation_ui_adapter import to_ui_packet,state_rows

RESEARCH=Path(__file__).resolve().parents[1]
OUT=RESEARCH/'.internal-reports/simulation-estimates'
REPORT=ROOT/'.internal-reports/2026-11-18-m3-simulation-estimates'
FIELDS=('vy','beta','yaw','bank','grade','gravity','yaw_bias','ax_bias','ay_bias','ay_corr')
BASE=dict(duration=30.,ramp=False,bank=0.,cf=1.,event=18.,steer=13.)
MATRIX=dict(flat=BASE,bank_pos=dict(BASE,bank=3.),bank_neg=dict(BASE,bank=-3.),
    bank_smooth=dict(BASE,bank=3.,smooth=2.),bank50=dict(BASE,bank=3.,rate='hold_imu50'),
    smooth50=dict(BASE,bank=3.,smooth=2.,rate='hold_imu50'),
    grade_pos=dict(BASE,grade=3.),grade_neg=dict(BASE,grade=-3.),grade_large=dict(BASE,grade=6.),
    bank_grade=dict(BASE,bank=3.,grade=3.),bank_grade50=dict(BASE,bank=3.,grade=3.,rate='hold_imu50'),
    bank_launch=dict(BASE,bank=3.,event=5.),ramp_grade=dict(BASE,grade=3.,ramp=True,duration=40.,steer=8.),
    cf_drop=dict(BASE,cf=.8),cr_drop=dict(BASE,cr=.6),iz_low=dict(BASE,inertia_scale=.8))
FAULTS=('slope_missing','slope_stale','slope_future','slope_wrong_clock','ax_wrong_clock',
    'missing_level','missing_projection','missing_noise','missing_rear','revoke','lease_expire',
    'missing_ax','gap_imu40','gyro_spike','m3_reset','hidden_bias','hidden_roll','hidden_ax_bias',
    'source_relabel','future_source')


def prepare(dataset,name,fault=None):
    settings,_=inputs(dataset,name)
    records=list(read_inputs(dataset/(name+'-ego.csv'),'bank-study:'+name,settings.ekf.coordinate_contract))
    old=[r.sample for r in records]
    fault_stream=fault if fault not in ('slope_missing','slope_stale','slope_future','slope_wrong_clock','ax_wrong_clock',
        'lease_expire','missing_level','missing_projection','missing_noise','missing_rear','revoke') else None
    changed=stream(old,fault_stream)
    held=None;out=[]
    for record,s in zip(records,changed):
        slope=record.road_slope;t=s.raw.t
        if fault=='slope_stale':
            if t<18.:held=slope
            else:slope=held
        if fault=='slope_missing' and t>=18.:slope=Signal(None,False,slope.source_t)
        if fault=='slope_future' and t>=18.:slope=replace(slope,source_t=t+.02)
        out.append(SimulationInput(s,slope))
    until=out[-1].sample.raw.t;speed,pad,imu,projection=contracts(out[0].sample,until)
    rear=rear_evidence(out[0].sample,until,settings.nominal)
    binding=speed.binding
    ax=ScalarNoiseEvidence(binding,'ax',.05**2,0.,until,'white_distinct_source_times','declared-A:AX-noise-specification')
    slope=ScalarNoiseEvidence(binding,'road_slope_pct',.5**2,0.,until,'white_distinct_source_times','declared-A:ECU-slope-error-specification')
    if fault=='missing_level':pad=None
    if fault=='missing_projection':projection=None
    if fault=='missing_noise':imu=None
    if fault=='missing_rear':rear=None
    if fault=='slope_wrong_clock':slope=replace(slope,binding=replace(binding,clock_id='wrong'))
    if fault=='ax_wrong_clock':ax=replace(ax,binding=replace(binding,clock_id='wrong'))
    if fault=='lease_expire':
        pad=replace(pad,bias_valid_until_t=18.);imu=replace(imu,valid_until_t=18.)
        projection=replace(projection,valid_until_t=18.);rear=replace(rear,valid_until_t=18.)
        ax=replace(ax,valid_until_t=18.);slope=replace(slope,valid_until_t=18.)
    return settings,out,speed,dict(level_evidence=pad,imu_noise=imu,projection=projection,rear_model=rear),ax,slope


def capture(folder,name,dataset,fault=None):
    folder.mkdir(parents=True,exist_ok=False)
    settings,records,speed,evidence,axnoise,slopenoise=prepare(dataset,name,fault)
    backend=SimulationStateBackend(settings,speed);baseline=ForceBalanceM3Runtime(settings,speed)
    rows=[];controls=[];previews={};registry={};params=None;revoked=False;until=records[-1].sample.raw.t
    for record in records:
        s=record.sample;raw=s.raw;t=raw.t
        if params is None or params.m3_epoch!=s.m3_epoch:params=snapshot(settings,s,until)
        if fault=='revoke' and t>=18. and not revoked:
            backend.revoke_calibration('acquisition:service');baseline.revoke_calibration('acquisition:service');revoked=True
        result=backend.step(s,road_slope=record.road_slope,clock_id='research-bank-clock',parameters=params,
            ax_noise=axnoise,slope_noise=slopenoise,**evidence)
        old=baseline.step(s,clock_id='research-bank-clock',**evidence)
        assert result.native==old,'simulation point/grade/calibration adapter changed native filter'
        packet=to_ui_packet(result,params)
        assert packet['adaptation']['locked'] and packet['adaptation']['update_count']==0 and not packet['learning_allowed']
        row=dict(t=t,session=raw.frame_id.session_id,sensor_epoch=raw.frame_id.sensor_epoch,cycle=raw.frame_id.cycle_id,
            m3_epoch=s.m3_epoch,clock_id=result.clock_id,coordinate=raw.coordinate_contract,
            ay_source_t=raw.ay.source_t,r_source_t=raw.ego.r.source_t,slope_source_t=record.road_slope.source_t,
            native_reason=old.reason,native_qualified=old.valid,native_state=old.state,native_covariance=old.covariance,
            correction_covariance=result.correction_covariance,calibration_id=result.calibration_id,
            parameter_version=0,m6_locked=True,learning_allowed=False,updates=0,raw_ay=raw.ay.value)
        for key in FIELDS:
            ch=getattr(result,key)
            ev=hashlib.sha256(repr(ch.evidence).encode()).hexdigest()[:20] if ch.evidence else None
            if ev:registry[ev]=ch.evidence
            row.update({key:ch.value,key+'_quality':ch.quality,key+'_reason':ch.reason,key+'_source_t':ch.source_t,
                key+'_information_t':ch.information_t,key+'_valid_until_t':ch.valid_until_t,key+'_variance':ch.variance,
                key+'_evidence_id':ev})
        rows.append(row)
        slope=record.road_slope
        raw_grade=atan(slope.value/100.) if slope.valid and slope.value is not None and 0<=t-slope.source_t<=.03+1e-9 else None
        quasi=None
        if result.ay_bias.available and result.yaw_bias.available and raw.ay.valid and raw.ego.r.valid and raw.ego.v.valid:
            residual=raw.ay.value-result.ay_bias.value-raw.ego.v.value*(raw.ego.r.value-result.yaw_bias.value)
            if abs(residual)<9.81 and raw.ego.v.value>=3.:quasi=asin(residual/9.81)
        controls.append(dict(t=t,bank=old.bank_rad if old.valid else None,
            ay_corr=old.corrected_ay.signal.value if old.valid and old.corrected_ay_variance<=.15**2 else None,
            grade=None,raw_ecu_grade=raw_grade,quasi_steady_bank=quasi,
            bank_variance=old.covariance[3][3]/(9.81**2-old.state[3]**2) if old.valid else None))
        if round(t*100) in (0,300,500,800,1799,1800,1900,2000,2500,round(until*100)):
            previews[str(t)]=dict(packet=packet,rows=state_rows(packet))
    write_rows(folder/'simulation.csv',rows);write_rows(folder/'controls.csv',controls)
    dump(folder/'ui-preview.json',previews)
    dump(folder/'metadata.json',dict(name=name,fault=fault,settings=settings.as_dict(),
        evidence={k:asdict(v) if v is not None else None for k,v in dict(speed=speed,ax_noise=axnoise,slope_noise=slopenoise,**evidence).items()},
        evidence_registry=registry,ax_certificate=asdict(backend.ax.certificate) if backend.ax.certificate else None,
        input_sha256=hashlib.sha256(json.dumps([asdict(r) for r in records],sort_keys=True).encode()).hexdigest(),
        source_sha256={str(p):sha(p) for p in (RESEARCH/'vde').glob('*.py')},
        scope='Simulation point estimates only; native filter unchanged; current numeric availability NOT learning approval; M6 permanently locked.'))
    return rows,controls,records


def metric(rows,refs,key,refkey,start,end=float('inf'),angle=False,fresh=False):
    pairs=[(r,f) for r,f in zip(rows,refs) if start<=r['t']<end
        and (not fresh or r.get('slope_source_t' if key=='grade' else 'ay_source_t',r['t'])==r['t'])]
    valid=[(r,f) for r,f in pairs if r[key] is not None]
    es=[degrees(r[key]-float(f[refkey])) if angle else r[key]-float(f[refkey]) for r,f in valid]
    return dict(frames=len(pairs),available=len(valid),coverage=len(valid)/len(pairs) if pairs else None,error=error(es))


def run_case(folder,name,dataset,spec,fault=None):
    fault=fault or spec.get('rate');rows,control,records=capture(folder,name,dataset,fault)
    refs=scoring_references(dataset,name)  # FIRST GT/reference read after paired captures CLOSED.
    assert len(refs)==len(rows) and all(r['t']==float(f['t']) for r,f in zip(rows,refs))
    event=spec.get('event',18.)
    windows=dict(all=(0.,float('inf')),post8=(8.,float('inf')),transition=(event,event+2+spec.get('smooth',0.)),
        post_event=(event+2+spec.get('smooth',0.),float('inf')))
    result=dict(spec=spec,fault=fault,simulation={},control={},common={},fresh={},quality={})
    targets=dict(bank=('bank_ref',True),grade=('grade_ref',True),ay_corr=('ay_ref',False),
        vy=('vy_ref',False),beta=('beta_ref',True),yaw_bias=('b_r_ref',True),ax_bias=('b_ax_ref',False),ay_bias=('b_ay_ref',False))
    # Ego-only injected sensor bias is known to the scorer, never given to runtime.
    if fault in ('hidden_bias','hidden_ax_bias'):
        key,offset=('b_ay_ref',.3) if fault=='hidden_bias' else ('b_ax_ref',.08)
        refs=[dict(f,**{key:float(f[key])+(offset if float(f['t'])>=18. else 0.)}) for f in refs]
    for w,(lo,hi) in windows.items():
        result['simulation'][w]={key:metric(rows,refs,key,rkey,lo,hi,angle=angle) for key,(rkey,angle) in targets.items()}
        result['fresh'][w]={key:metric(rows,refs,key,rkey,lo,hi,angle=angle,fresh=True)
            for key,(rkey,angle) in targets.items() if key in ('bank','grade','ay_corr')}
        result['control'][w]={key:metric(control,refs,key,rkey,lo,hi,angle=angle) for key,(rkey,angle) in
            dict(bank=('bank_ref',True),ay_corr=('ay_ref',False),raw_ecu_grade=('grade_ref',True),quasi_steady_bank=('bank_ref',True)).items()}
        result['common'][w]={}
        for key in ('bank','ay_corr'):
            joint=[(a,b,f) for a,b,f in zip(rows,control,refs) if lo<=a['t']<hi and a[key] is not None and b[key] is not None]
            rkey,angle=targets[key]
            assert all(a[key]==b[key] for a,b,_ in joint),'point release changed qualified native mean'
            result['common'][w][key]=dict(n=len(joint),error=error([
                degrees(a[key]-float(f[rkey])) if angle else a[key]-float(f[rkey]) for a,b,f in joint]))
        result['quality'][w]={key:dict(Counter(r[key+'_quality'] for r in rows if lo<=r['t']<hi)) for key in FIELDS}
    dump(folder/'results.json',result)
    print(name,fault,{key:dict(cov=round(result['simulation']['post8'][key]['coverage'],4),
        rmse=result['simulation']['post8'][key]['error']['rmse']) for key in ('bank','grade','ay_corr')},flush=True)


def freeze():
    folder=OUT/'heldout';folder.mkdir(parents=True,exist_ok=False)
    paths=[p for d in ('vde','benchmarks','tests') for p in (RESEARCH/d).glob('*.py')]
    paths+=list((ROOT/'script/sim').rglob('*.py'))+[REPORT/'protocol-initial.json']
    dump(folder/'source-freeze.json',{str(p):sha(p) for p in paths})
    with ZipFile(folder/'source-freeze.zip','x') as z:
        for k,p in enumerate(paths):z.write(p,f'{k:03d}-{p.name}')


def main():
    p=argparse.ArgumentParser();p.add_argument('phase',choices=('dev','generate','heldout','negative'))
    p.add_argument('--shard',type=int,choices=(0,1,2,3),default=0);args=p.parse_args()
    if args.phase=='dev':
        name='bank50-s7602';dataset=RESEARCH/'.internal-reports/uncertainty-contract/heldout/datasets'/name
        run_case(OUT/'development'/name,name,dataset,MATRIX['bank50'])
    elif args.phase=='generate':
        freeze();manifest={}
        for seed in (7801,7802,7803):
            for case,spec in MATRIX.items():
                name=f'{case}-s{seed}';manifest[name]=dict(native_generate(OUT/'heldout',name,seed,spec),scenario=case)
        dump(OUT/'heldout/datasets-manifest.json',manifest);print('Generated',len(manifest),'fresh datasets',flush=True)
    elif args.phase=='heldout':
        for i,(name,r) in enumerate(json.loads((OUT/'heldout/datasets-manifest.json').read_text()).items()):
            if i%4==args.shard:run_case(OUT/'heldout/captures'/name,name,OUT/'heldout/datasets'/name,r['spec'])
    else:
        for i,fault in enumerate(FAULTS):
            if i%4==args.shard:run_case(OUT/'negative/captures'/fault,'bank_grade-s7801',
                OUT/'heldout/datasets/bank_grade-s7801',MATRIX['bank_grade'],fault)


if __name__=='__main__':main()
