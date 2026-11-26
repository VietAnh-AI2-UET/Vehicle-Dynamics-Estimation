"""M3 force-balance capture with frozen comparators; GT only after capture."""
import argparse
import ast
from collections import Counter
from dataclasses import asdict, replace
import hashlib
import json
from math import degrees
from pathlib import Path
import shutil
from time import perf_counter_ns

import numpy as np

from vde.bank_aware_m3 import BankAwareM3Runtime, BankM3Config
from vde.bias_removal import Signal
from vde.force_balance_m3 import ForceBalanceM3Runtime, ForceBalanceConfig, RearForceEvidence
from .bank_m3_study import OLD, ROOT, contracts, dump, inputs, metrics, paired, sha, write_rows
from .bank_m3_io import scoring_references

PREVIOUS = Path(__file__).parents[1]/'.internal-reports/2026-11-17-m3-bank-runtime'
PROFILES = ('old_bank','old_bank_no_guard','force_balance_old_guard','force_balance')


def read_trace(path):
    import csv
    with Path(path).open(newline='',encoding='utf-8') as f:rows=list(csv.DictReader(f))
    numbers=('t','sensor_epoch','cycle','m3_epoch','ay_source_t','yaw_source_t','raw_ay','vy','beta','yaw',
        'bank','gravity','correction_variance','correction_information_t','calibration_information_t',
        'calibration_support_end_t','bias','bias_source_t','gyro_bias_source_t','information_t',
        'valid_until_t','model_information_t','model_guard_score','force_input_source_t',
        'nominal_force_residual','nominal_force_variance','nis','corrected_ay')
    for r in rows:
        r['valid']=r['valid']=='True'
        r['force_input_new_information']=r.get('force_input_new_information')=='True'
        for name in numbers:r[name]=float(r[name]) if r.get(name) else None
        for name in ('state','covariance','correction_covariance','input_cross'):
            r[name]=ast.literal_eval(r[name]) if r.get(name) else None
    return rows


def rear_evidence(sample,until,nominal):
    from vde.lateral_calibration import SensorBinding
    return RearForceEvidence(SensorBinding.from_sample(sample,'research-bank-clock'),0.,until,
        (nominal.mass_kg,nominal.inertia_kgm2,nominal.lf_m,nominal.lr_m,nominal.cr_n_per_rad),.05,
        'rear-linear-force_front-resultant-at-lf',True,
        'declared-nominal-rear-applicability:conditional-axle-force-balance')


def modify(samples,fault):
    """Explicit ego-only stress producers; originals/GT files untouched."""
    rows = []; held = None
    for original in samples:
        s = original; t=s.raw.t
        if fault in ('hold_ay50','hold_imu50'):
            if s.raw.frame_id.cycle_id % 2 == 0: held=(s.raw.ay,s.raw.ego.r)
            ego=replace(s.raw.ego,r=held[1]) if fault=='hold_imu50' else s.raw.ego
            s=replace(s,raw=replace(s.raw,ay=held[0],ego=ego))
        if fault=='missing_ay' and 18.<=t<19.:
            s=replace(s,raw=replace(s.raw,ay=Signal(None,False,s.raw.ay.source_t)))
        if fault=='hidden_bias' and t>=18.:
            s=replace(s,raw=replace(s.raw,ay=replace(s.raw.ay,value=s.raw.ay.value+.3)))
        if fault=='hidden_roll' and t>=18.:
            extra=float(9.81*np.sin(np.radians(2.)))
            s=replace(s,raw=replace(s.raw,ay=replace(s.raw.ay,value=s.raw.ay.value+extra)))
        if fault=='gyro_spike' and 18.<=t<18.03:
            r=replace(s.raw.ego.r,value=s.raw.ego.r.value+.05)
            s=replace(s,raw=replace(s.raw,ego=replace(s.raw.ego,r=r)))
        if fault=='m3_reset' and t>=18.:s=replace(s,m3_epoch=1)
        rows.append(s)
    return rows


def capture(settings,samples,profile,*,fault=None,noise=None):
    samples=modify(samples,fault)
    speed,pad,imu,projection=contracts(samples[0],samples[-1].raw.t,noise)
    rear=rear_evidence(samples[0],samples[-1].raw.t,settings.nominal)
    if fault=='missing_level':pad=None
    if fault=='missing_noise':imu=None
    if fault=='missing_projection':projection=None
    if fault=='missing_rear_model':rear=None
    if fault=='wrong_rear_clock':rear=replace(rear,binding=replace(rear.binding,clock_id='other'))
    if fault=='wrong_rear_nominal':rear=replace(rear,nominal_signature=(999.,)*5)
    if fault=='unapproved_rear':rear=replace(rear,approved=False)
    if fault=='rear_expire':rear=replace(rear,valid_until_t=18.)
    if fault=='cal_expire':pad=replace(pad,bias_valid_until_t=18.)
    if fault=='colored_unknown':imu=replace(imu,temporal_model='unknown_colored')
    if profile.startswith('old'):
        config=BankM3Config(guard_motion=profile!='old_bank_no_guard')
        runtime=BankAwareM3Runtime(settings,speed,config)
    else:
        config=ForceBalanceConfig(guard_policy='acceleration' if profile=='force_balance_old_guard' else 'innovation')
        runtime=ForceBalanceM3Runtime(settings,speed,config)
    rows=[];certificates={};elapsed=[];revoked=False
    for s in samples:
        if fault=='revoke' and s.raw.t>=18. and not revoked:
            runtime.revoke_calibration('acquisition:service-event');revoked=True
        kwargs=dict(clock_id='research-bank-clock',level_evidence=pad,imu_noise=imu,projection=projection)
        if not profile.startswith('old'):kwargs['rear_model']=rear
        start=perf_counter_ns();out=runtime.step(s,**kwargs);elapsed.append((perf_counter_ns()-start)/1e6)
        if out.calibration_id:
            evidence=dict(bias=asdict(out.ay_bias),gyro=asdict(out.gyro_bias),
                information_t=out.calibration_information_t,support_end_t=out.calibration_support_end_t)
            if out.calibration_id in certificates:assert certificates[out.calibration_id]==evidence
            certificates[out.calibration_id]=evidence
        rows.append(dict(t=s.raw.t,session=s.raw.frame_id.session_id,sensor_epoch=s.raw.frame_id.sensor_epoch,
            cycle=s.raw.frame_id.cycle_id,m3_epoch=s.m3_epoch,ay_source_t=s.raw.ay.source_t,
            yaw_source_t=s.raw.ego.r.source_t,raw_ay=s.raw.ay.value,valid=out.valid,reason=out.reason,
            vy=out.vy_mps,beta=out.beta_rad,yaw=out.yaw_rate_radps,bank=out.bank_rad,gravity=out.gravity_mps2,
            corrected_ay=out.corrected_ay.signal.value if out.corrected_ay else None,
            correction_variance=out.corrected_ay_variance,correction_covariance=out.correction_joint_covariance,
            correction_information_t=out.corrected_ay.correction.information_t if out.corrected_ay else None,
            covariance=out.covariance,state=out.state,updates='|'.join(out.imu_updates),nis=out.nis,
            contract_reason=out.contract_reason,motion_reason=out.motion_reason,
            calibration_id=out.calibration_id,calibration_information_t=out.calibration_information_t,
            calibration_support_end_t=out.calibration_support_end_t,
            bias=out.ay_bias.value if out.ay_bias else None,bias_source_t=out.ay_bias.source_t if out.ay_bias else None,
            gyro_bias_source_t=out.gyro_bias.source_t if out.gyro_bias else None,information_t=out.information_t,
            valid_until_t=out.valid_until_t,model_reason=getattr(out,'model_reason',None),
            model_information_t=getattr(out,'model_information_t',None),model_guard_score=getattr(out,'model_guard_score',None),
            force_input_source_t=getattr(out,'force_input_source_t',None),
            force_input_new_information=getattr(out,'force_input_new_information',False),
            input_cross=getattr(out,'raw_ay_noise_cross_state',None),
            nominal_force_residual=getattr(out,'nominal_force_residual',None),
            nominal_force_variance=getattr(out,'nominal_force_variance',None),
            nominal_force_status=getattr(out,'nominal_force_status',None)))
    return rows,dict(profile=profile,config=asdict(config),state_settings=settings.as_dict(),
        input_sha256=hashlib.sha256(json.dumps([asdict(s) for s in samples],sort_keys=True).encode()).hexdigest(),
        prior_policy='declared marginal bounds, unknown nuisance correlation envelope; no GT',
        certificates=certificates,pad=asdict(pad) if pad else None,imu=asdict(imu) if imu else None,
        projection=asdict(projection) if projection else None,rear_model=asdict(rear) if rear else None,
        runtime_sources={str(p):sha(p) for p in (Path(__file__).parents[1]/'vde').glob('*.py')},
        nominal_source=dict(path=str(ROOT/'data/ui-online-local/nominal-override.csv'),
                            sha256=sha(ROOT/'data/ui-online-local/nominal-override.csv')),
        host_timing_ms=dict(zip(('p50','p95','p99','max'),map(float,np.percentile(elapsed,[50,95,99,100])))),
        timing_scope='Python host all steps, no pacing, not ECU timing; independent processes may share CPU')


def run_case(output,directory,name,*,profiles=PROFILES,fault=None,noise=None,start=0.,cached=None):
    settings,samples=inputs(directory,name)
    captures={};metadata={}
    for profile in profiles:
        captures[profile],metadata[profile]=capture(settings,samples,profile,fault=fault,noise=noise)
        write_rows(output/(profile+'.csv'),captures[profile]);dump(output/(profile+'-metadata.json'),metadata[profile])
    if cached is not None:
        old_meta=json.loads((cached/'joint_bank-metadata.json').read_text())
        assert old_meta['input_sha256']==next(iter(metadata.values()))['input_sha256']
        for path,h in old_meta['runtime_sources'].items():assert sha(path)==h
        shutil.copy2(cached/'joint_bank.csv',output/'old_bank.csv')
        dump(output/'old_bank-metadata.json',dict(old_meta,cached_source=str(cached),cached_sha256=sha(cached/'joint_bank.csv')))
        captures={'old_bank':read_trace(output/'old_bank.csv'),**captures}
        metadata['old_bank']=old_meta
    assert len({m['input_sha256'] for m in metadata.values()})==1
    # First GT/reference read AFTER every runtime profile capture in this case.
    refs=scoring_references(directory,name)
    assert all(len(rows)==len(refs) and all(r['t']==float(f['t']) for r,f in zip(rows,refs)) for rows in captures.values())
    result=dict(profiles={p:dict(all=metrics(rows,refs),post12=metrics(rows,refs,12.),
            evaluation=metrics(rows,refs,start),post18=metrics(rows,refs,18.)) for p,rows in captures.items()},
        paired={p:paired(captures[next(iter(captures))],rows,refs,start) for p,rows in captures.items()},
        guard_ablation=paired(captures.get('force_balance_old_guard',captures[next(iter(captures))]),
                              captures[profiles[-1]],refs,start),
        scoring_start=start,fault=fault)
    dump(output/'results.json',result)
    for p,s in result['profiles'].items():
        print(name,fault,p,'coverage',round(s['all']['coverage'],4),'post12',round(s['post12']['coverage'],4),
              'vy',s['evaluation']['vy']['rmse'],'bank',s['evaluation']['bank_deg']['mean'],flush=True)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset',default='integration_cf_drop')
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    run_case(args.output,OLD/'datasets'/args.dataset,args.dataset,start=20. if args.dataset!='straight' else 12.)


if __name__=='__main__':main()
