"""Build a trace of causal raw windows and apply qualified RLS receipts on the next frame."""

import csv
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np

from capture_raw_rls import REFRESH, prior
from replay_motion import causal, tick
from tilt_source import TiltJoin, read_tilt, stationary_measurement
from replay_grid import check_hashes
from motion import Accepted, CHANNELS, Motion
from raw_model import Learner, Window, design, fit


MODES = ('nominal','raw')


def collect(source, settings):
    seal = prior.read_json(source/'capture-seal.json')
    check_hashes(seal['files'])
    original = Path(seal['source'])
    nominal = prior.NominalVehicleParameters(**prior.read_json(original/'runtime.json')['nominal'])
    sensor = settings.experiment['tilt_sensor']
    static = settings.experiment['static_bias']
    join = TiltJoin(read_tilt(Path(seal['sensor']),sensor),static)
    gyro = []
    bias = None
    gyro_count = settings.conf['gyro_static_samples']
    rows = []
    old = None
    with ((original/'trace.csv').open(encoding='utf-8',newline='') as trace,
          gzip.open(original/'packets.jsonl.gz','rt',encoding='utf-8') as archive):
        for stamp,(row,line) in enumerate(zip(csv.DictReader(trace),archive,strict=True)):
            assert row['packet_sha256']==hashlib.sha256(line.encode('utf-8')).hexdigest()
            payload = json.loads(line)
            p,decision = payload['packet'],payload['decision']
            sample,x = p['sample'],p['estimate']
            raw = sample['raw']
            fid = raw['frame_id']
            identity = (fid['session_id'],fid['sensor_epoch'],sample['m3_epoch'],p['clock_id'])
            assert p['clock_id']==sensor['capture_clock'] and tick(raw['t'])==stamp==fid['cycle_id']
            assert raw['t']==float(row['t'])==decision['t'] and fid==decision['frame_id']
            assert decision['gate_open']==(row['gate_open']=='True')
            assert (decision['m6_locked'] and x['m6_locked'] and not decision['learning_allowed']
                    and not x['learning_allowed'] and decision['m6_updates']==x['parameter_version']==0)
            assert p['parameters']['version']==0
            if identity!=old:
                gyro.clear()
                bias = None
                old = identity
            angular = raw['ego']['r']
            ay_var = p['model_evidence']['ay_sigma_mps2']**2
            still = stationary_measurement(raw,static['max_speed_mps'],ay_var)
            if len(gyro)<gyro_count and still and angular['valid'] and angular['source_t']==raw['t']:
                gyro.append((stamp,angular['value']))
                if len(gyro)==gyro_count:
                    bias = float(np.mean([pair[1] for pair in gyro]))
            tilt,cal,tilt_status = join.step(stamp,fid['sensor_epoch'],still)
            q = causal.lateral.qualified_packet(payload,row,nominal)
            ready = watermarked = None
            retained = dict(t=raw['t'],sha=row['packet_sha256'],identity=identity,gate=decision['gate_open'],
                            gate_reason=decision['reason'],sample=ready,inputs=None,init=None,oldest=watermarked,
                            reason=tilt_status, static=None)
            if tilt is not None and q is not None and q['speed']>settings.experiment['fit']['min_speed_mps']:
                assert q['identity']==identity and tilt.source<=tilt.arrival<=stamp<=tilt.expiry
                speed,steer,gravity = q['speed'],q['values'][0],tilt.gravity
                retained['inputs'] = (steer,speed,gravity)
                retained['init'] = (x['vy']['value'],x['yaw']['value'])
                retained['reason'] = 'missing_static_calibration'
                if cal is not None and bias is not None:
                    assert (tilt.epoch==cal.epoch==fid['sensor_epoch']
                            and cal.last_source<=cal.information<=stamp<=cal.expiry)
                    assert gyro[0][0] <= gyro[-1][0] <= stamp
                    retained['sample'] = (speed,steer,gravity,angular['value']-bias,raw['ay']['value']-cal.bias)
                    retained['oldest'] = min(stamp,tilt.source,tick(raw['ego']['v']['source_t']))
                    retained['reason'] = 'qualified'
                    retained['static'] = (gyro[0][0],gyro[-1][0],cal.first_source,cal.last_source,cal.information,cal.expiry)
            if q is None:
                retained['reason'] = 'B_unqualified'
            rows.append(retained)
    assert len(rows)==seal['frames']
    return nominal,rows


def windows(rows, nominal, rules, width, use_joint):
    block = tick(rules['subwindow_s'])
    schedule = tick(rules['try_period_s'])
    assert width%block==0
    rho = None if use_joint else nominal.inertia_kgm2/nominal.mass_kg
    samples = np.array([r['sample'] if r['sample'] else [np.nan]*5 for r in rows])
    last_gap = -1
    prepared = {}
    for stamp,row in enumerate(rows):
        if row['sample'] is None or row['sample'][0]<=rules['minimum_speed_mps']:
            last_gap = stamp
        elif stamp and rows[stamp-1]['identity']!=row['identity']:
            last_gap = stamp-1
        if stamp%schedule and not row['gate']:
            continue
        first = stamp-width
        if first<=last_gap:
            prepared[stamp] = (None,'short_qualified_window')
            continue
        window = samples[first:stamp+1]
        if np.ptp(window[:,0]) > rules['max_speed_span_mps']:
            prepared[stamp] = (None,'speed_span')
            continue
        phi,response = design(window,prior.PERIOD,block,nominal.lf_m,nominal.lr_m,rho)
        theta,reason = fit(phi,response,rules)
        oldest = min(r['oldest'] for r in rows[first:stamp+1])
        prepared[stamp] = (Window(first,stamp,oldest,phi,response,theta) if theta is not None else None,reason)
    return prepared


def receipt(rows, proof, current, stamp, learner, nominal_rho):
    def window_info(window):
        lines = rows[window.first:window.end+1]
        assert len({r['static'] for r in lines})==1
        digest = hashlib.sha256(''.join(r['sha'] for r in lines).encode('utf-8')).hexdigest()
        return dict(first=window.first,end=window.end,oldest=window.oldest,independent=window.independent.tolist(),
                    packet_sequence_sha256=digest,source_packets=len(lines),static_calibration=lines[0]['static'])
    proof_record,check_record = map(window_info,(proof,current))
    theta = learner.theta.tolist()
    return dict(issued_tick=stamp,first_applied_tick=stamp+1,gate_packet_sha256=rows[stamp]['sha'],
                clock_epoch_identity=rows[stamp]['identity'],version=learner.version,theta=theta[:2],
                rho=theta[2] if len(theta)==3 else nominal_rho,covariance=learner.covariance.tolist(),
                proposal=proof_record,confirmation=check_record)


def replay(folder, rows, nominal, variant, rules, prepared, warmup, *, align_steer=False):
    folder.mkdir(parents=True,exist_ok=False)
    rho = nominal.inertia_kgm2/nominal.mass_kg
    initial = [nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg]
    joint = variant['inertia']=='joint'
    if joint:
        initial.append(rho)
    schedule = tick(rules['try_period_s'])
    learner = Learner(initial,variant['forgetting'],rules,tick(variant['window_s']),tick(rules['confirm_max_wall_s']))
    model = Motion(nominal,prior.PERIOD)
    warm = tick(warmup)
    hold = 0
    previous_inputs = None
    refined_motion = False
    parameter_path,motion_path,receipt_path = (folder/p for p in ('parameters.csv.gz','motion.csv.gz','receipts.jsonl'))
    with (gzip.open(parameter_path,'xt',encoding='utf-8',newline='',compresslevel=3) as parameters,
          gzip.open(motion_path,'xt',encoding='utf-8',newline='',compresslevel=3) as movements,
          receipt_path.open('x',encoding='utf-8') as proofs):
        for stamp,row in enumerate(rows):
            identity,gate = row['identity'],row['gate']
            same_epoch = learner.identity==identity
            if not same_epoch:
                refined_motion = False
            model.bind(identity)
            apply_version = model.accepted.version if model.accepted else 0
            score = dict(t=row['t'],gate_open=gate,score_valid=False,applied_version=apply_version,packet_sha256=row['sha'])
            if row['inputs'] is None:
                model.reset()
                values = (['']*len(CHANNELS),)*len(MODES)
            else:
                if align_steer and same_epoch and previous_inputs is not None:
                    # Current steering is available now. Advance the previous
                    # interval using its speed and gravity, with no future input.
                    steer, speed, gravity = previous_inputs
                    model.advance(row['inputs'][0] if refined_motion else steer, speed, gravity)
                all_outputs = model.output(stamp,*row['inputs'],row['init'])
                values = (all_outputs[0],all_outputs[3])
                score['score_valid'] = stamp-model.start>=warm
            score.update({mode+'_'+key:v for mode,y in zip(MODES,values,strict=True)
                          for key,v in zip(CHANNELS,y,strict=True)})
            previous = learner.theta,learner.covariance,learner.version
            window,window_reason = prepared.get(stamp,(None,'not_scheduled'))
            reason,committed = learner.step(stamp,identity,gate,window,stamp%schedule==0,
                                            row['sample'] is not None and row['sample'][0]>rules['minimum_speed_mps'])
            begin = end = None
            if committed:
                proposal,confirmation = committed
                assert gate and row['sample'] is not None
                begin,end = proposal.oldest,confirmation.end
                current = receipt(rows,proposal,confirmation,stamp,learner,rho)
                refined_motion = 'output_error_refinement' in current
                proofs.write(json.dumps(current,allow_nan=False)+'\n')
                model.receive(Accepted(stamp,learner.version,identity,*current['theta'],current['rho']),stamp)
            elif same_epoch:
                assert learner.theta is previous[0] and learner.covariance is previous[1] and learner.version==previous[2]
                hold += 1
            if row['inputs'] is not None and not align_steer:
                model.advance(*row['inputs'])
            previous_inputs = row['inputs']
            cf,cr = map(float,learner.theta[:2])
            ku = (nominal.lr_m/cf-nominal.lf_m/cr)/(nominal.lf_m+nominal.lr_m)
            param = dict(t=row['t'],gate_open=gate,gate_reason=row['gate_reason'],packet_sha256=row['sha'],
                input_reason=row['reason'],window_reason=window_reason,raw_reason=reason,raw_Cf_m=cf,raw_Cr_m=cr,
                raw_K_us=ku,raw_covariance=json.dumps(learner.covariance.tolist()),
                raw_sigma_cf=float(learner.covariance[0,0]**.5),raw_sigma_cr=float(learner.covariance[1,1]**.5),
                raw_updated=bool(committed),raw_updates=learner.version,
                raw_support_begin=rows[begin]['t'] if begin is not None else '',
                raw_support_end=rows[end]['t'] if end is not None else '')
            if stamp==0:
                parameter_write = csv.DictWriter(parameters,fieldnames=list(param))
                motion_write = csv.DictWriter(movements,fieldnames=list(score))
                parameter_write.writeheader()
                motion_write.writeheader()
            parameter_write.writerow(param)
            motion_write.writerow(score)
    result = dict(frames=len(rows),updates=learner.version,hold=hold,variant=variant,reasons=dict(learner.reasons),
                  hashes={str(path):prior.link.sha(path) for path in (parameter_path,motion_path,receipt_path)})
    prior.write_json(folder/'sealed.json',result)
    return result
