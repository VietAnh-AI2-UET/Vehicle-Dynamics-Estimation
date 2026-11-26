"""Compare a frozen proposal to a strictly later raw-sensor window."""

from collections import defaultdict
from dataclasses import replace
import csv
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from capture_confirm import prior
from fit_region import response
from guarded_motion import evidence
from replay_motion import accepted_from, causal, read_tilt, TiltJoin, tick
from tilt_source import stationary_measurement


METRICS = ('yaw_rmse','force_rmse','abs_gravity_delta')


def load(folder, experiment, settings):
    seal = prior.read_json(folder/'capture-seal.json')
    m6 = folder/'m6-isolated'
    m6_seal=prior.read_json(m6/'sealed.json')
    assert all(prior.link.sha(Path(p))==h for p,h in dict(seal['files'],**m6_seal['hashes']).items())
    source = Path(seal['source'])
    nominal = prior.NominalVehicleParameters(**prior.read_json(source/'runtime.json')['nominal'])
    sensor = experiment['tilt_sensor']
    config = experiment['static_bias']
    join= TiltJoin(read_tilt(Path(seal['sensor']),sensor),config)
    with gzip.open(m6/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        updates={r['tick']:r for r in map(json.loads,f)}
    records=[]
    gyro=[]
    identity=None
    with (prior.estimation_guard(), (source/'trace.csv').open(encoding='utf-8',newline='') as original,
          (m6/'trace.csv').open(encoding='utf-8',newline='') as trace,
          gzip.open(source/'packets.jsonl.gz','rt',encoding='utf-8') as raw_data):
        for frame,(r,m,line) in enumerate(zip(csv.DictReader(original),csv.DictReader(trace),raw_data,strict=True)):
            assert r['t']==m['t'] and tick(float(r['t']))==frame
            assert r['packet_sha256']==m['packet_sha256']==hashlib.sha256(line.encode()).hexdigest()
            p=json.loads(line)
            packet,d=p['packet'],p['decision']
            raw=packet['sample']['raw']
            f=raw['frame_id']
            ident=(f['session_id'],f['sensor_epoch'],packet['sample']['m3_epoch'],packet['clock_id'])
            assert packet['clock_id']==sensor['capture_clock'] and frame==f['cycle_id']
            assert d['gate_open']==(r['gate_open']=='True') and d['m6_locked'] and not d['learning_allowed']
            if ident!=identity:
                identity=ident
                gyro.clear()
            y=raw['ego']['r']
            still=stationary_measurement(raw,config['max_speed_mps'],packet['model_evidence']['ay_sigma_mps2']**2)
            if still is not None and len(gyro)<settings['gyro_static_samples'] and y['valid'] and y['source_t']==raw['t']:
                gyro.append(y['value'])
            tilt,cal,tilt_status=join.step(frame,f['sensor_epoch'],still)
            q=causal.lateral.qualified_packet(p,r,nominal)
            row=dict(t=float(r['t']),identity=identity,gate=d['gate_open'],tilt_status=tilt_status,
                     sha=r['packet_sha256'])
            if tilt is not None and q is not None and q['speed']>experiment['fit']['min_speed_mps']:
                x=packet['estimate']
                row.update(steer=q['values'][0],speed=q['speed'],g=tilt.gravity,init=(x['vy']['value'],x['yaw']['value']),
                           oldest=min(frame,tick(raw['ego']['v']['source_t']),tilt.source))
                if cal is not None and len(gyro)==settings['gyro_static_samples']:
                    row['channels']=[q['values'][2]-float(np.mean(gyro)),q['values'][5]-cal.bias]
            if frame in updates:
                assert 'channels' in row
                value=accepted_from(r,m,updates[frame],identity,frame,tilt)
                row['offer']=dict(value=value,region=updates[frame]['region'],support=updates[frame]['support'])
            records.append(row)
    assert len(records)==seal['frames'] and sum('offer' in r for r in records)==m6_seal['updates']
    return nominal,records


def offered_kind(offer, guard, calibration):
    return evidence(offer['region'],calibration['loss_cutoff'],guard['max_profile_span_m2'])


def disjoint(proposal, validation):
    return (proposal['value'].identity==validation['value'].identity and
            validation['support']['earliest_dynamic_source_tick']>proposal['value'].tick)


def predict(proposal, validator, frames, nominal, config, kind):
    assert disjoint(proposal,validator)
    s=validator['support']
    end=validator['value'].tick
    window=frames[s['window_start_tick']:end+1]
    if (len(window)!=tick(config['window_s'])+1 or
            any('channels' not in r or r['identity']!=proposal['value'].identity for r in window)):
        return None
    assert min(r['oldest'] for r in window)==s['earliest_dynamic_source_tick']
    value=proposal['value']
    ratio=(value.cf_m,value.cr_m)
    model=(replace(nominal,inertia_kgm2=value.rho*nominal.mass_kg) if kind=='profile_used' else nominal)
    speed=np.array([r['speed'] for r in window])
    if np.ptp(speed)>config['max_speed_span_mps']:
        return None
    inputs=np.array([[r['steer'],r['g']] for r in window])
    measured=np.array([r['channels'] for r in window])
    scale=np.array([config['yaw_sigma_radps'],config['force_sigma_mps2']])
    forced,aux=response(ratio,model,float(speed.mean()),prior.PERIOD,inputs)
    basis=(aux[:,:,:2]/scale[None,:,None]).reshape(-1,2)
    residual=((measured-forced)/scale).ravel()
    coeff,_,rank,_=np.linalg.lstsq(basis,residual,rcond=None)
    if rank!=2:
        return None
    physical=(residual-basis@coeff).reshape(-1,2)*scale
    changed,_=response(ratio,model,float(speed.mean()),prior.PERIOD,inputs+[0.,1.])
    direction=((changed-forced)/scale).ravel()
    terms,_,rank,_=np.linalg.lstsq(np.column_stack((basis,direction)),residual,rcond=None)
    yaw,force=np.sqrt(np.mean(physical**2,axis=0))
    return dict(yaw_rmse=float(yaw),force_rmse=float(force),abs_gravity_delta=float(abs(terms[2])),
                signed_gravity_delta=float(terms[2])) if rank==3 else None


def limits(groups, settings):
    blocks=[dict(cluster=k,count=len(g), maxima={m:max(v[m] for v in g) for m in METRICS})
            for k,g in sorted(groups.items())]
    assert len(blocks)>=settings['min_training_blocks']
    cut={m:max(settings['minimums'][m],float(np.quantile([b['maxima'][m] for b in blocks],
                      settings['training_quantile'],method='higher'))) for m in METRICS}
    return dict(limits=cut,blocks=blocks,validations=sum(b['count'] for b in blocks))


def train(nominal, frames, plan, guard, experiment, calibration, event):
    sets=defaultdict(list)
    pairs=[r['offer'] for r in frames if 'offer' in r and r['offer']['support']['earliest_dynamic_source_tick']>=event]
    for i,proposal in enumerate(pairs):
        kind=offered_kind(proposal,guard,calibration)
        if kind not in ('profile_used','nominal_compatible'):
            continue
        for future in pairs[i+1:]:
            end=future['value'].tick
            if end-proposal['value'].tick>tick(plan['pending_expiry_s']):
                break
            if disjoint(proposal,future) and offered_kind(future,guard,calibration) in ('profile_used','nominal_compatible'):
                stats=predict(proposal,future,frames,nominal,experiment['fit'],kind)
                if stats:
                    sets[(end-event)//tick(plan['training_block_s'])].append(stats)
    return limits(sets,plan)
