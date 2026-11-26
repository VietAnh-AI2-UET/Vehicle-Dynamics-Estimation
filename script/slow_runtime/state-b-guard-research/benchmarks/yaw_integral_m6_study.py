"""Fixed 100Hz yaw-only integral identification; original M5 masks and raw sources."""
import argparse
from bisect import bisect_right
from collections import Counter
from dataclasses import asdict
from datetime import datetime, timezone
import gzip
import hashlib
import json
from pathlib import Path
from time import perf_counter
from zipfile import ZipFile

import numpy as np

from .bank_m3_io import table
from .isolated_force_rls_study import CASES, capture_source, capture_guard, sha, dump
from vde.backend_contract import ParameterSnapshot
from vde.bias_feedback import FrameId
from vde.bias_removal import Signal
from vde.lateral_calibration import SensorBinding
from vde.online_bias_pilot import BiasPilotEvidence
from vde.state_pipeline import PipelineSettings
from vde.yaw_integral_m6 import (YawIntegralConfig,YawIntegralM6,YawLearningPermit,YawM5Evidence,YawRawInput)

RESEARCH=Path(__file__).resolve().parents[1]
ROOT=RESEARCH.parents[1]
REPORT=ROOT/'.internal-reports/2026-11-20-m6-yaw-integral'
PREVIOUS=RESEARCH/'.internal-reports/m6-isolated-100hz/run-20261120'


def raw_item(payload, digest, archive):
    """Select raw input only; full original state/covariance stays in immutable archive.

    M5 booleans are original producer evidence, not an invented health mapping.
    Cache hashes are checked against the prior audited capture manifest.
    """
    p=payload['packet'];sample=p['sample'];raw=sample['raw'];ego=raw['ego'];g=payload['decision']
    fid=FrameId(**raw['frame_id'])
    sensors=dict(p['model_evidence']['sensors']);sensors['binding']=SensorBinding(**sensors['binding'])
    sensors=BiasPilotEvidence(**sensors)
    params=dict(p['parameters']);params['frame_id']=FrameId(**params['frame_id'])
    params['ratios']=tuple(params['ratios'])
    if params['covariance'] is not None:params['covariance']=tuple(map(tuple,params['covariance']))
    params=ParameterSnapshot(**params)
    token=YawM5Evidence(FrameId(**g['frame_id']),g['m3_epoch'],g['t'],g['clock_id'],
        g['gate_open'],g['state_qualified'],g['correction_qualified'],g['prediction'],g['degraded'],
        g['observation_added'],g['valid_until_t'],g['reason'],digest,str(archive)+'#cycle='+str(fid.cycle_id))
    signal=lambda x:Signal(**x) if x is not None else None
    return YawRawInput(fid,sample['m3_epoch'],raw['t'],p['clock_id'],raw['coordinate_contract'],
        signal(ego['v']),signal(sample['steering_wheel_angle']),signal(ego['r']),
        tuple(signal(s) for s in ego['wheels']) if ego['wheels'] is not None else (),sensors,
        p['model_evidence']['steering_sigma_handwheel_rad'],p['model_evidence']['parameter_relative_sigma'],
        p['model_evidence']['speed_wheel_noise_independent'],params,token)


def items(path):
    with gzip.open(path,'rt',encoding='utf-8') as f:
        for line in f:
            yield raw_item(json.loads(line),hashlib.sha256(line.encode()).hexdigest(),path)


def freeze(output):
    old=json.loads((PREVIOUS/'source-frozen.json').read_text(encoding='utf-8'))
    assert all(sha(ROOT/p)==h for p,h in old['files'].items()),'Prior experiment source changed'
    for folder,files in old['input_captures'].items():
        assert all(sha(Path(folder)/name)==h for name,h in files.items()),'Original M3/M5 capture changed'
    sources=list((RESEARCH/'vde').glob('*.py'))+[
        RESEARCH/'benchmarks/yaw_integral_m6_study.py',RESEARCH/'tests/test_yaw_integral_m6.py',
        RESEARCH/'benchmarks/isolated_force_rls_study.py',REPORT/'protocol.json']
    frozen=dict(utc=datetime.now(timezone.utc).isoformat(),files={str(p.relative_to(ROOT)):sha(p) for p in sources},
        config=asdict(YawIntegralConfig()),original_capture_manifest_sha256=sha(PREVIOUS/'source-frozen.json'),
        source_and_capture_verified=True)
    dump(output/'source-frozen.json',frozen)
    with ZipFile(output/'source-frozen.zip','x') as z:
        for p in sources:z.write(p,str(p.relative_to(ROOT)))
    return frozen


def capture(output,name,mode):
    folder=output/(name+'-'+mode);folder.mkdir(exist_ok=False)
    source=capture_source(name,mode);started=perf_counter();reasons=Counter()
    audit=dict(frames=0,updates=0,attempts=0,exact_freeze_skips=0,M5_mask_unchanged=True,
        M3_feedback=False,UI_M6_updates=0,GT_read_blocked=True,raw_only_regression=True,
        full_original_covariance_preserved_by_archive_reference=True)
    with capture_guard():
        meta=json.loads((source/'metadata.json').read_text(encoding='utf-8'))
        assert meta['rate']==100
        nominal=PipelineSettings.from_dict(meta['settings']).nominal
        stream=iter(items(source/'packets.jsonl.gz'));first=next(stream)
        binding=SensorBinding(first.frame_id.session_id,first.frame_id.sensor_epoch,first.coordinate_contract,first.clock_id)
        permit=YawLearningPermit(binding,first.m3_epoch,tuple((nominal.mass_kg,nominal.inertia_kgm2,
            nominal.lf_m,nominal.lr_m,nominal.cf_n_per_rad,nominal.cr_n_per_rad,nominal.steering_ratio)),
            first.sensors.information_t,first.sensors.valid_until_t,'local:user-authorized-M6-yaw-integral-only')
        learner=YawIntegralM6(nominal,permit);initial=asdict(learner.result())
        def entries():
            yield first
            yield from stream
        with (folder/'capture.csv').open('x',encoding='utf-8',newline='') as f, \
             gzip.open(folder/'fits.jsonl.gz','xt',encoding='utf-8',compresslevel=3) as fitfile:
            import csv
            writer=None
            for item in entries():
                before=learner.result();parameter_before=repr(item.parameters)
                r=learner.step(item);gate=item.m5
                if not r.updated:
                    assert r.theta==before.theta and r.covariance==before.covariance and r.update_count==before.update_count
                    audit['exact_freeze_skips']+=1
                else:
                    assert gate.gate_open and gate.state_qualified and gate.correction_qualified
                    assert gate.observation_added and not gate.prediction and not gate.degraded
                    assert r.window.end_t==item.t and max(r.window.source_times)<=item.t
                    audit['updates']+=1
                assert item.parameters.version==0 and repr(item.parameters)==parameter_before
                assert all(10<=q<=100 for q in r.theta) and np.linalg.eigvalsh(r.covariance).min()>0
                if r.attempted:
                    audit['attempts']+=1
                    fitfile.write(json.dumps(asdict(r),allow_nan=False)+'\n')
                std=np.sqrt(np.diag(r.covariance))
                row=dict(t=item.t,session=item.frame_id.session_id,sensor_epoch=item.frame_id.sensor_epoch,
                    cycle=item.frame_id.cycle_id,m3_epoch=item.m3_epoch,clock_id=item.clock_id,
                    gate_open=gate.gate_open,gate_reason=gate.reason,state_qualified=gate.state_qualified,
                    prediction=gate.prediction,degraded=gate.degraded,observation_added=gate.observation_added,
                    updated=r.updated,attempted=r.attempted,reason=r.reason,update_count=r.update_count,quality=r.quality,
                    Cf_m=r.theta[0],Cr_m=r.theta[1],covariance=json.dumps(r.covariance),
                    conditional_std_Cf=float(std[0]),conditional_std_Cr=float(std[1]),
                    K_us=(nominal.lr_m/r.theta[0]-nominal.lf_m/r.theta[1])/(nominal.lf_m+nominal.lr_m),
                    source_window_start=r.window.start_t if r.window else None,source_window_end=r.window.end_t if r.window else None,
                    last_estimate_t=r.last_estimate_t,relative_singular=json.dumps(r.relative_singular),
                    normalized_residual=r.normalized_residual,raw_gyro_source_t=item.yaw_rate.source_t,
                    raw_speed_source_t=item.speed.source_t,original_packet_sha256=gate.original_packet_sha256,
                    original_covariance_reference=gate.original_covariance_reference,
                    M3_parameter_version=0,upstream_UI_M6_locked=True,applied_to_M3=False)
                if writer is None:writer=csv.DictWriter(f,fieldnames=list(row));writer.writeheader()
                writer.writerow(row);reasons[r.reason]+=1;audit['frames']+=1
        assert audit['frames']==meta['frames']
        dump(folder/'runtime-audit.json',audit)
        dump(folder/'metadata.json',dict(name=name,mode=mode,source=str(source),dataset=meta['dataset'],
            initial=initial,final=asdict(learner.result()),permit=asdict(permit),nominal=asdict(nominal),
            rate=100,config=asdict(learner.config),capture_seconds=perf_counter()-started,reasons=dict(reasons),
            previous_force_result=str(PREVIOUS/(name+'-'+mode)/'metrics.json')))
    print(json.dumps(dict(case=name,mode=mode,**audit,seconds=round(perf_counter()-started,2),
        final=learner.result().theta)),flush=True)


def score(folder,name,event):
    meta=json.loads((folder/'metadata.json').read_text(encoding='utf-8'))
    dataset=Path(meta['dataset']);rows=table(folder/'capture.csv')
    gt=table(dataset/(name+'-gt.csv'))
    assert len(rows)==len(gt) and all(float(r['t'])==float(g['t']) for r,g in zip(rows,gt))
    measured={r['parameter']:float(r['value']) for r in table(dataset/'vehicle-measured.csv')}
    reference={r['parameter']:float(r['value']) for r in table(dataset/'vehicle-reference.csv')}
    disturbance=dataset.parents[1]/'configs'/name/(name+'-disturbance.csv')
    changes=table(disturbance) if disturbance.exists() else [dict(t=0.,Cf_scale=1.,Cr_scale=1.,m_add_kg=0.)]
    change_times=[float(c['t']) for c in changes]
    t=np.array([float(r['t']) for r in rows]);truth=[]
    for stamp in t:
        cond=changes[max(0,bisect_right(change_times,stamp+1e-9)-1)];m=measured['m']+float(cond['m_add_kg'])
        truth.append((reference['Cf0']*float(cond['Cf_scale'])/m,reference['Cr0']*float(cond['Cr_scale'])/m))
    truth=np.array(truth);theta=np.array([[float(r['Cf_m']),float(r['Cr_m'])] for r in rows])
    error=100*(theta/truth-1);nominal_error=100*(np.array(meta['initial']['theta'])/truth-1)
    windows=[('whole',0.,float('inf')),('after10s',10.,float('inf'))]
    if event is not None:windows.extend([('event',event,event+6.),('late',event+6.,float('inf'))])
    metrics=[]
    for window,lo,hi in windows:
        mask=(t>=lo)&(t<hi);selected=[r for r,keep in zip(rows,mask) if keep];last=np.flatnonzero(mask)[-1]
        metrics.append(dict(window=window,frames=len(selected),updates=sum(r['updated']=='True' for r in selected),
            gate_open_seconds=.01*sum(r['gate_open']=='True' for r in selected),
            final_ratios=theta[last].tolist(),final_truth=truth[last].tolist(),final_error_pct=error[last].tolist(),
            nominal_error_pct=nominal_error[last].tolist(),reasons=dict(Counter(r['reason'] for r in selected)),
            ratio_RMSE_pct=np.sqrt(np.mean(error[mask]**2,axis=0)).tolist()))
    changed=len(set(tuple(x) for x in truth))>1;joint=np.all(abs(error)<=10.,axis=1);entry=None
    if changed and event is not None:
        for k in np.flatnonzero(t>=event):
            if k+100<len(t) and joint[k:k+101].all():
                entry=dict(t=float(t[k]),confirmation_t=float(t[k+100]),wall_delay=float(t[k]-event),
                    gate_open_elapsed_s=.01*sum(r['gate_open']=='True' for r in rows if event<=float(r['t'])<=t[k]))
                break
    exposure=.01*sum(r['gate_open']=='True' for r in rows if event is None or float(r['t'])>=event)
    status=('not_applicable_no_ratio_change' if not changed else 'pass' if entry and entry['gate_open_elapsed_s']<=10.
        else 'not_evaluable_insufficient_exposure' if exposure<10. else 'fail')
    baseline=json.loads(Path(meta['previous_force_result']).read_text(encoding='utf-8'))
    result=dict(case=name,mode=meta['mode'],metrics=metrics,final_error_pct=error[-1].tolist(),
        final_ratios=theta[-1].tolist(),final_truth=truth[-1].tolist(),final_both_within10pct=bool(joint[-1]),
        baseline_force_error_pct=baseline['final_error_pct'],nominal_error_pct=nominal_error[-1].tolist(),
        ratio_change_present=changed,joint_band_entry_one_second=entry,convergence_10s_gate_time=status,
        scope='exact timestamp scoring only; no runtime truth/state substitution; same original M5 mask')
    dump(folder/'metrics.json',result)
    return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False);frozen=freeze(args.output)
    for name,_ in CASES:
        for mode in ('integrated','continuous'):capture(args.output,name,mode)
    # No reference/GT/config I/O until every runtime capture has closed.
    results=[score(args.output/(name+'-'+mode),name,event) for name,event in CASES for mode in ('integrated','continuous')]
    assert all(sha(ROOT/p)==h for p,h in frozen['files'].items()),'Frozen source changed during experiment'
    dump(args.output/'metrics.json',results)
    print(json.dumps(dict(scoring_complete=True,results=[dict(case=r['case'],mode=r['mode'],
        error=r['final_error_pct'],within10=r['final_both_within10pct']) for r in results])),flush=True)


if __name__=='__main__':main()
