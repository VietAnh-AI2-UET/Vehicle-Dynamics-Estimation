"""Use qualified, convention-matched lateral and yaw residuals on sealed AC-07 cycles."""

import argparse
from collections import Counter, defaultdict
import gzip
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.linalg import block_diag

HERE = Path(__file__).resolve().parent
YAW = HERE.parent/'2026-11-23-member-b-ac07-yaw-prediction'
sys.path.insert(0,str(YAW))
import yaw_prediction as yaw

prior, paired, joint = yaw.prior, yaw.paired, yaw.joint
SCORES = ('joint_relative', 'joint_bound', 'yaw_same_mask')


def qualified_packet(record, row, nominal):
    p, d = record['packet'], record['decision']
    if not (d['state_qualified'] and d['correction_qualified'] and d['native_qualified']
            and not d['prediction'] and not d['degraded']):
        return None
    x = p['estimate']
    s = p['sample']
    raw = s['raw']
    t = raw['t']
    assert float(row['t']) == d['t'] == x['t'] == t
    assert raw['frame_id'] == d['frame_id'] == x['frame_id']
    assert s['m3_epoch'] == d['m3_epoch'] == x['m3_epoch']
    assert p['clock_id'] == d['clock_id'] == x['clock_id']
    assert d['m6_locked'] and x['m6_locked'] and not d['learning_allowed'] and x['parameter_version']==0
    assert d['valid_until_t'] is not None and d['valid_until_t'] >= t
    assert 'conditional_nominal_Cf_Cr_Iz' in x['assumptions']
    yaw_rate, angle, speed, ay = raw['ego']['r'], s['steering_wheel_angle'], raw['ego']['v'], raw['ay']
    assert all(r['valid'] and np.isfinite(r['value']) for r in (yaw_rate,angle,speed,ay))
    assert yaw_rate['source_t'] == angle['source_t'] == ay['source_t'] == t
    assert 0 <= t-speed['source_t'] <= joint.CONFIG.source_max_age_s+1e-9
    gravity, bias, kinematic, force = x['gravity'], x['ay_bias'], x['ay_corr'], d['specific_ay']
    assert gravity['quality']=='model_estimate' and bias['quality']=='online_tracking'
    assert kinematic['quality']==force['quality']=='model_estimate'
    assert all(c['target_t']==t and c['information_t']<=c['source_t']<=t<=c['valid_until_t'] and c['evidence']
               for c in (gravity,bias,kinematic,force))
    assert force['source_t'] == kinematic['source_t'] == t
    assert x['correction_covariance_kind']=='upper_bound_unknown_raw_AY_posterior_correlation'
    native = x['native']
    producer = x['bias_producer']
    assert native['valid'] and native['state_names'][2:4]==['gravity','b_ay']
    assert native['state']==producer['joint_state'] and native['covariance']==producer['joint_covariance']
    assert native['state'][2:4]==[gravity['value'],bias['value']]
    posterior = np.asarray(native['covariance'])[2:4,2:4]
    assert np.isfinite(posterior).all() and np.allclose(posterior,posterior.T,atol=1e-12,rtol=0)
    assert np.linalg.eigvalsh(posterior).min()>=-1e-10
    assert np.array_equal(np.diag(posterior),[gravity['variance'],bias['variance']])
    model = p['model_evidence']
    sensor = model['sensors']
    ay_var = model['ay_sigma_mps2']**2
    assert sensor['information_t']<=t<=min(sensor['valid_until_t'],model['valid_until_t'])
    assert np.isclose(force['value'],ay['value']-bias['value'],rtol=0,atol=1e-12)
    assert np.isclose(kinematic['value'],force['value']-gravity['value'],rtol=0,atol=1e-12)
    bound = np.asarray(x['correction_covariance'])
    assert np.allclose(bound,2*block_diag(ay_var,posterior),rtol=1e-12,atol=1e-14)
    assert np.isclose(kinematic['variance'],2*(ay_var+posterior.sum()),rtol=1e-12,atol=1e-14)
    assert np.isclose(force['variance'],2*(ay_var+posterior[1,1]),rtol=1e-12,atol=1e-14)
    frame = raw['frame_id']
    identity = (frame['session_id'],frame['sensor_epoch'],s['m3_epoch'],p['clock_id'])
    variance = (sensor['gyro_sigma_radps']**2,ay_var,(model['steering_sigma_handwheel_rad']/nominal.steering_ratio)**2)
    return dict(t=t, earliest=min(t,gravity['source_t'],bias['source_t'],speed['source_t']),
                identity=identity, variance=variance, posterior=posterior, speed=speed['value'],
                values=[angle['value']/nominal.steering_ratio,gravity['value'],yaw_rate['value'],
                        force['value'],kinematic['value'],ay['value']])


def collect_cycles(source, pairs, protocol):
    runtime = prior.read_json(source/'runtime.json')
    nominal = prior.NominalVehicleParameters(**runtime['nominal'])
    trace = source/'trace.csv'
    assert runtime['trace_sha256']==prior.link.sha(trace)
    lengths = yaw.tick(protocol['period_s'])
    starts = {r['cycle']:yaw.tick(r['validation_source_t'][0]) for r in pairs}
    indices = {tick:cycle for cycle,start in starts.items() for tick in range(start,start+lengths)}
    checks, counts = defaultdict(list), defaultdict(Counter)
    rows = prior.table(trace)
    with gzip.open(source/'packets.jsonl.gz','rt',encoding='utf-8') as f:
        for index,(line,row) in enumerate(zip(f,rows,strict=True)):
            cycle = indices.get(index)
            if cycle is None:
                continue
            assert hashlib.sha256(line.encode('utf-8')).hexdigest()==row['packet_sha256']
            assert yaw.tick(float(row['t']))==index
            value = qualified_packet(json.loads(line),row,nominal)
            counts[cycle]['qualified' if value is not None else 'not_qualified'] += 1
            if value is not None:
                checks[cycle].append(value)
    blocks = {}
    for cycle,start in starts.items():
        candidates = checks[cycle]
        assert sum(counts[cycle].values())==lengths
        if len(candidates)/lengths < protocol['minimum_qualified_cycle_fraction']:
            blocks[cycle] = (None,'insufficient_qualified_fraction')
            continue
        if len({r['identity'] for r in candidates})!=1 or len({r['variance'] for r in candidates})!=1:
            blocks[cycle] = (None,'mixed_identity_or_acquisition')
            continue
        blocks[cycle] = (project_cycle(candidates,start*prior.PERIOD,protocol), 'ok')
    return nominal, blocks, dict(counts)


def projection(t, frequencies):
    phase = 2*np.pi*np.outer(t,frequencies)
    design = np.column_stack([np.ones(len(t)),t-np.mean(t),np.cos(phase),np.sin(phase)])
    if np.linalg.matrix_rank(design)!=design.shape[1]:
        raise ValueError('harmonic projection has insufficient rank')
    inverse = np.linalg.pinv(design)
    n = len(frequencies)
    return np.vstack([inverse[2:2+n],-inverse[2+n:]])


def project_cycle(rows, origin, protocol):
    t = np.asarray([r['t']-origin for r in rows])
    w = projection(t,protocol['frequencies_hz'])
    h = w@np.asarray([r['values'] for r in rows])
    n = len(protocol['frequencies_hz'])
    amps = h[:n]+1j*h[n:]
    if np.min(abs(amps[:,0]))<protocol['minimum_steering_tone_rad'] or np.min(abs(amps[:,2:4]))<1e-6:
        return None
    assert np.allclose(amps[:,4],amps[:,3]-amps[:,1],rtol=0,atol=1e-12)
    return dict(coeff=amps, projection=w, posterior=np.asarray([r['posterior'] for r in rows]),
                variance=rows[0]['variance'], earliest=min(r['earliest'] for r in rows),
                v_range=[min(r['speed'] for r in rows),max(r['speed'] for r in rows)])


def response(theta, rho, speed, nominal, frequencies):
    cf,cr = theta[:2]
    lf,lr = nominal.lf_m,nominal.lr_m
    c = np.array([-(cf+cr)/speed, (-lf*cf+lr*cr)/speed])
    a = np.array([[c[0],c[1]-speed],[c[1]/rho,-(lf**2*cf+lr**2*cr)/(rho*speed)]])
    b = np.array([[cf,-1.],[lf*cf/rho,0.]])
    s = 2j*np.pi*np.asarray(frequencies)
    states = np.linalg.solve(s[:,None,None]*np.eye(2)-a,np.broadcast_to(b,(len(s),2,2)))
    return np.stack([states[:,1,:],c@states+np.array([cf,0.])],axis=1)


def real_map(transfer):
    a,b = np.diag(transfer.real),np.diag(transfer.imag)
    return np.block([[a,-b],[b,a]])


def covariance_bound(block, nominal_transfer, include_cross=True):
    w = block['projection']
    yaw_var,ay_var,steer_var = block['variance']
    covariance_tones = w@w.T
    steer = np.vstack([real_map(nominal_transfer[:,i,0]) for i in range(2)])
    gravity = np.vstack([real_map(nominal_transfer[:,i,1]) for i in range(2)])
    bias = np.vstack([np.zeros_like(covariance_tones),np.eye(len(covariance_tones))])
    raw = block_diag(yaw_var*covariance_tones,ay_var*covariance_tones) + steer@(steer_var*covariance_tones)@steer.T
    influence = np.stack([gravity@w,bias@w],axis=2).transpose(1,0,2)
    p = np.array(block['posterior'])
    if not include_cross:
        p[:,0,1] = p[:,1,0] = 0.
    # Cov(sum z_t) <= N sum Cov(z_t) without posterior cross-time knowledge.
    posterior = len(p)*np.einsum('nij,njk,nlk->il',influence,p,influence)
    # Bound unknown raw-posterior correlation without claiming independence.
    result = 2*(raw+posterior)
    return (result+result.T)/2


def measure(theta, rho, speed, block, nominal, frequencies, chol):
    h = block['coeff']
    predicted = np.einsum('foi,fi->fo',response(theta,rho,speed,nominal,frequencies),h[:,:2])
    errors = h[:,2:4]-predicted
    kinematic_residual = h[:,4]-(predicted[:,1]-h[:,1])
    assert np.allclose(kinematic_residual,errors[:,1],rtol=0,atol=1e-12)
    relative = 100*abs(errors/h[:,2:4])
    z = np.concatenate([np.r_[column.real,column.imag] for column in errors.T])
    return dict(joint_relative=float(np.sqrt(np.mean(relative**2))),
                joint_bound=float(np.sqrt(np.mean(np.linalg.solve(chol,z)**2))),
                yaw_same_mask=float(np.sqrt(np.mean(relative[:,0]**2))),
                relative_by_tone_and_channel=relative.tolist(),
                max_kinematic_specific_residual_difference=float(np.max(abs(kinematic_residual-errors[:,1]))))


def extract(seed, source, original, protocol):
    nominal, blocks, counts = collect_cycles(source,original['eligible'],protocol)
    frequencies = protocol['frequencies_hz']
    base = [nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg]
    out, skipped, covariance_cross = [],Counter(),[]
    for row in original['eligible']:
        block, reason = blocks[row['cycle']]
        if block is None:
            skipped[row['kind'],reason if reason!='ok' else 'unresolved_tones'] += 1
            continue
        speed = row['frozen_speed_mps']
        if block['earliest']<=row['t'] or max(abs(v-speed) for v in block['v_range'])>joint.CONFIG.max_speed_span_mps:
            skipped[row['kind'],'later_cycle_source_age_or_speed'] += 1
            continue
        anchored_response = response(base,row['rho'],speed,nominal,frequencies)
        covariance = covariance_bound(block,anchored_response)
        independent_posterior = covariance_bound(block,anchored_response,include_cross=False)
        n = covariance.shape[0]//2
        a = np.linalg.norm(covariance[:n,n:])
        cross = dict(yaw_force_matrix_norm=float(a), posterior_cross_term_effect=float(
            np.linalg.norm(covariance-independent_posterior)/np.linalg.norm(covariance)))
        covariance_cross.append(cross)
        chol = np.linalg.cholesky(covariance)
        held = measure(row['held'],row['rho'],speed,block,nominal,frequencies,chol)
        proposed = measure(row['candidate'],row['rho'],speed,block,nominal,frequencies,chol)
        features = {key:held[key]-proposed[key] for key in SCORES}
        features['original_yaw'] = row['improvement']
        h = block['coeff']
        out.append(dict(**row, lateral_held=held,lateral_candidate=proposed,features=features,covariance=cross,
                        gravity_relative_to_force_pct=(100*abs(h[:,1]/h[:,3])).tolist(),
                        bias_relative_to_force_pct=(100*abs((h[:,5]-h[:,3])/h[:,3])).tolist()))
    return dict(seed=seed,eligible=out,cycle_counts=counts,covariance_cross=covariance_cross,
                skipped=[dict(kind=k,reason=r,count=n) for (k,r),n in sorted(skipped.items())])


def as_score(item,key):
    return dict(**{name:value for name,value in item.items() if name!='rows'},
                rows=[{**r,'improvement':r['features'][key]} for r in item['rows']])


def main(output):
    output.mkdir(parents=True)
    before = paired.workspace_snapshot()
    protocol = prior.read_json(HERE/'protocol.json')
    origin = (HERE/protocol['yaw_run']).resolve()
    original_threshold = prior.read_json(origin/'trained-threshold.json')['selected']['threshold']
    pairs = {x['seed']:x for x in prior.read_json(origin/'blind-predictions.json')}
    arms = {}
    files = [Path(__file__),HERE/'protocol.json',origin/'blind-predictions.json',origin/'frozen.json',origin/'trained-threshold.json',
             YAW/'yaw_prediction.py',joint.BASIS/'study.py']
    for seed in protocol['development_seeds']+protocol['held_out_seeds']:
        archive = yaw.PREVIOUS if seed in protocol['development_seeds'] else yaw.CONFIRM
        source = archive/'run-verified'/f'seed-{seed}'/protocol['plant_policy']/'source'
        arms[seed] = source
        files.extend(source/name for name in ('trace.csv','runtime.json','packets.jsonl.gz'))
    frozen = {str(p):prior.link.sha(p) for p in files}
    prior.write_json(output/'frozen.json',dict(protocol=protocol,hashes=frozen))
    with prior.estimation_guard():
        blind = {}
        for seed,source in arms.items():
            print(f'Blind yaw + AY comparison {seed}',flush=True)
            blind[seed] = extract(seed,source,pairs[seed],protocol)
        prior.write_json(output/'blind-predictions.json',list(blind.values()))
    blind_hash = prior.link.sha(output/'blind-predictions.json')

    def labels(seed):
        source = arms[seed]
        x = prior.read_json(source/'metrics.json')
        assert x['seed']==seed and x['policy']==protocol['plant_policy']
        assert x['runtime']['trace_sha256']==prior.link.sha(source/'trace.csv')
        return yaw.label(blind[seed],x['event'],10.)

    development = [labels(seed) for seed in protocol['development_seeds']]
    trained = {key:yaw.train_threshold([[r for r in as_score(x,key)['rows'] if r['kind']=='nominal_proposal']
                                        for x in development]) for key in SCORES}
    trained['original_yaw'] = dict(selected=dict(threshold=original_threshold))
    prior.write_json(output/'trained-thresholds.json',trained)
    threshold_hash = prior.link.sha(output/'trained-thresholds.json')
    held = [labels(seed) for seed in protocol['held_out_seeds']]
    assert prior.link.sha(origin/'blind-predictions.json')==prior.read_json(origin/'summary.json')['blind_prediction_sha256']
    summary = {}
    for key,calibration in trained.items():
        threshold = calibration['selected']['threshold']
        detect = lambda items,kind:[yaw.summary_row(as_score(item,key),threshold,protocol,kind) for item in items]
        performance = detect(held,'nominal_proposal')
        summary[key] = dict(threshold=threshold, development=detect(development,'nominal_proposal'),
                           held_out=performance, confirmation_audit=detect(held,'released_confirmation'),
                           meets_all_held_out=all(item['passes'] for item in performance))
    assert prior.link.sha(output/'blind-predictions.json')==blind_hash
    assert prior.link.sha(output/'trained-thresholds.json')==threshold_hash
    assert all(prior.link.sha(Path(p))==d for p,d in frozen.items())
    assert before==paired.workspace_snapshot()
    prior.write_json(output/'summary.json',dict(scores=summary,
        minimum_qualified_fractions={x['seed']:min(c.get('qualified',0)/sum(c.values()) for c in x['cycle_counts'].values())
                                     for x in blind.values()},
        blind_sha256=blind_hash, threshold_sha256=threshold_hash, diagnostic_updates=0, UI_M6_locked=True))
    prior.write_json(output/'scored-candidates.json',development+held)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
