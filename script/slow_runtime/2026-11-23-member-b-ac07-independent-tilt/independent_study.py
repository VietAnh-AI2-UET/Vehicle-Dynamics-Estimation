"""Compare independent synthetic tilt with archived B using the same proposals."""

import argparse
from collections import Counter, defaultdict
import csv
from dataclasses import asdict
import gzip
import hashlib
import json
from pathlib import Path
import sys

import numpy as np

from acquire import HERE, earlier, paired, prior, joint
from tilt_source import TiltJoin, read_tilt, stationary_measurement, tick

sys.path.insert(0,str(HERE.parent/'2026-11-23-member-b-ac07-yaw-lateral'))
import lateral_prediction as lateral
from script.sim.vehicle import G

yaw = lateral.yaw
MODES = ('original_B','tilt_with_B_bias','tilt_with_still_bias')


def variants(b,tilt,calibration):
    steer,g_b,rotation,f_b,a_b,ay = b['values']
    force = ay-calibration.bias
    return {
        MODES[0]:[steer,g_b,rotation,f_b,a_b],
        MODES[1]:[steer,tilt.gravity,rotation,f_b,f_b-tilt.gravity],
        MODES[2]:[steer,tilt.gravity,rotation,force,force-tilt.gravity],
    }


def trace_frames(source, sensor, prediction_rows, output, protocol, nominal):
    trace = source/'trace.csv'
    runtime = prior.read_json(source/'runtime.json')
    assert runtime['trace_sha256']==prior.link.sha(trace)
    steps = TiltJoin(read_tilt(sensor,protocol['tilt_sensor']),protocol['static_bias'])
    rows = prior.table(trace)
    periods = {p['cycle']:p['start'] for p in prediction_rows}
    lookup = {f:i for i,t in periods.items() for f in range(t,t+tick(protocol['period_s']))}
    packed = defaultdict(list)
    counts = Counter()
    with (
        gzip.open(source/'packets.jsonl.gz','rt',encoding='utf-8') as packets,
        gzip.open(output/'correction.csv.gz','wt',encoding='utf-8',newline='') as observations,
    ):
        writer = csv.writer(observations)
        writer.writerow(('t','B_qualified','tilt_status','tilt_source_t','tilt_arrival_t','tilt_valid_until_t','tilt_gravity',
                         'tilt_gravity_variance','B_gravity','B_bias','standstill_bias','standstill_bias_variance',
                         'standstill_information_t','standstill_valid_until_t'))
        for frame,(trace_row,line) in enumerate(zip(rows,packets,strict=True)):
            assert hashlib.sha256(line.encode('utf-8')).hexdigest()==trace_row['packet_sha256']
            packet = json.loads(line)
            p = packet['packet']
            t = float(trace_row['t'])
            raw = p['sample']['raw']
            epoch = raw['frame_id']['sensor_epoch']
            assert raw['frame_id']['cycle_id']==frame and raw['t']==t and tick(t)==frame
            assert p['clock_id']==protocol['tilt_sensor']['capture_clock']
            model = p['model_evidence']
            stationary = stationary_measurement(raw,protocol['static_bias']['max_speed_mps'],model['ay_sigma_mps2']**2)
            tilt,calibration,reason = steps.step(frame,epoch,stationary)
            b = lateral.qualified_packet(packet,trace_row,nominal)
            counts[reason] += 1
            counts['B_qualified'] += b is not None
            counts['common_qualified'] += b is not None and tilt is not None and calibration is not None
            clock = lambda x:x*prior.PERIOD
            if b is not None:
                assert p['estimate']['parameter_version']==0 and packet['decision']['m6_locked']
            writer.writerow((t,b is not None,reason,clock(tilt.source) if tilt else '',
                clock(tilt.arrival) if tilt else '',clock(tilt.expiry) if tilt else '',tilt.gravity if tilt else '',
                tilt.variance if tilt else '',b['values'][1] if b else '',b['values'][5]-b['values'][3] if b else '',
                calibration.bias if calibration else '',calibration.variance if calibration else '',
                clock(calibration.information) if calibration else '',clock(calibration.expiry) if calibration else ''))
            cycle = lookup.get(frame)
            if cycle is not None and b is not None and tilt is not None and calibration is not None:
                packed[cycle].append(dict(t=t,speed=b['speed'],identity=b['identity'],
                    earliest=min(b['earliest'],clock(tilt.source)),values=variants(b,tilt,calibration)))
    return packed,periods,dict(counts),asdict(steps.calibration) if steps.calibration else None


def project(samples,start,protocol):
    if len(samples)/tick(protocol['period_s'])<protocol['minimum_qualified_cycle_fraction']:
        return None,'insufficient_common_coverage'
    if len({row['identity'] for row in samples})!=1:
        return None,'mixed_identity'
    speed = [r['speed'] for r in samples]
    if np.ptp(speed)>joint.CONFIG.max_speed_span_mps:
        return None,'speed_span'
    t = np.array([r['t']-start*prior.PERIOD for r in samples])
    w = lateral.projection(t,protocol['frequencies_hz'])
    coeff = {}
    for mode in MODES:
        axes = w@np.array([r['values'][mode] for r in samples])
        a,b = np.split(axes,2)
        h = a+1j*b
        if min(min(abs(h[:,0])),min(abs(h[:,2])),min(abs(h[:,3])))<.001:
            return None,'unresolved_tones'
        assert np.allclose(h[:,4],h[:,3]-h[:,1],rtol=0,atol=1e-12)
        coeff[mode] = h
    return dict(coeff=coeff,earliest=min(r['earliest'] for r in samples),
                samples=len(samples),speed=[min(speed),max(speed)]),'qualified'


def error(theta,rho,speed,nominal,frequencies,observed):
    model = lateral.response(theta,rho,speed,nominal,frequencies)
    prediction = np.einsum('foi,fi->fo',model,observed[:,:2])
    residual = observed[:,2:4]-prediction
    kinematic = observed[:,4]-(prediction[:,1]-observed[:,1])
    assert np.allclose(kinematic,residual[:,1],rtol=0,atol=1e-12)
    mismatch = 100*abs(residual/observed[:,2:4])
    return dict(loss=float(np.sqrt(np.mean(mismatch**2))),per_tone_and_channel=mismatch.tolist())


def blind(seed,item,output,protocol):
    config,data,source,baseline,experimental,sensor = item
    assert prior.link.sha(experimental/'trace.csv')==prior.read_json(experimental/'sealed.json')['trace']
    runtime = prior.read_json(source/'runtime.json')
    nominal = prior.NominalVehicleParameters(**runtime['nominal'])
    offers = yaw.models_from_trace(experimental/'trace.csv','causal','nominal_proposal')
    for pair in offers:
        cycle,start,end = yaw.affine_cycle_bounds(pair['t'],dict(period_s=protocol['period_s'],steering_origin_s=18.,settling_cycles=1))
        pair.update(cycle=cycle,start=start,end=end)
    skipped = Counter()
    retained = [r for r in offers if r['end']<=runtime['counts']['frames']]
    skipped['incomplete_later_cycle'] = len(offers)-len(retained)
    packed,periods,counts,calibration = trace_frames(source,sensor,retained,output,protocol,nominal)
    blocks = {cycle:project(packed[cycle],start,protocol) for cycle,start in periods.items()}
    original = {float(r['t']):r for r in prior.table(source/'trace.csv')}
    ego = Path(runtime['dataset'])/'ac07_load300-ego.csv'
    assert prior.link.sha(ego)==runtime['ego_sha256']
    ego_rows = prior.table(ego)
    rows = []
    for pair in retained:
        quality = original[pair['t']]
        assert quality['packet_sha256']==pair['packet_sha256'] and quality['gate_open']=='True'
        block,reason = blocks[pair['cycle']]
        if block is None:
            skipped[reason]+=1
            continue
        speed = float(ego_rows[tick(pair['t'])]['Vehicle speed'])/3.6
        if block['earliest']<=pair['t'] or max(abs(v-speed) for v in block['speed'])>joint.CONFIG.max_speed_span_mps:
            skipped['later_cycle_support_or_speed']+=1
            continue
        comparisons = {}
        for method,h in block['coeff'].items():
            a,b = [error(pair[key],pair['rho'],speed,nominal,protocol['frequencies_hz'],h) for key in ('held','candidate')]
            comparisons[method] = dict(held=a,candidate=b,improvement=a['loss']-b['loss'])
        rows.append(dict(**pair,validation_source_t=[block['earliest'],(pair['end']-1)*prior.PERIOD],
                         samples=block['samples'],comparisons=comparisons))
    report = dict(seed=seed,eligible=rows,skipped=dict(skipped),counts=counts,calibration=calibration,
                  nominal_offers=len(offers),correction_sha256=prior.link.sha(output/'correction.csv.gz'))
    prior.write_json(output/'blind.json',report)
    return report


def rms(values):
    return float(np.sqrt(np.mean(np.asarray(values)**2))) if len(values) else None


def score_signals(output, data, bank, protocol):
    with gzip.open(output/'correction.csv.gz','rt',encoding='utf-8',newline='') as f:
        rows = list(csv.DictReader(f))
    truth = prior.table(data/(data.name+'-sim-truth.csv'))
    knots = protocol['bank_knots_s_deg']
    ramps = [(t,u) for (t,x),(u,y) in zip(knots,knots[1:]) if x!=y] if bank=='transition' else []
    dropout = protocol['tilt_sensor']['dropout_transition_s'] if bank=='transition' else []
    outcomes = {s:dict(B_g=[],new_g=[],B_bias=[],still_bias=[],missing=0,eligible=0) for s in ('all','ramp','dropout')}
    for p,q in zip(rows,truth,strict=True):
        t = float(p['t'])
        assert t==float(q['t'])
        if p['B_qualified']!='True':
            continue
        scopes = ['all']
        if any(a<=t<b for a,b in ramps): scopes.append('ramp')
        # Include the delivery lag which follows a loss of original sensor frames.
        if dropout and dropout[0]<=t<dropout[1]+protocol['tilt_sensor']['delay_s']: scopes.append('dropout')
        for scope in scopes:
            s = outcomes[scope]
            s['eligible']+=1
            if not(p['tilt_gravity'] and p['standstill_bias']):
                s['missing']+=1
                continue
            g,b = G*np.sin(float(q['bank_ref'])),float(q['b_ay_ref'])
            for key,value in (('B_g',float(p['B_gravity'])-g),('new_g',float(p['tilt_gravity'])-g),
                              ('B_bias',float(p['B_bias'])-b),('still_bias',float(p['standstill_bias'])-b)):
                s[key].append(value)
    return {scope:{**{key:rms(x) for key,x in values.items() if isinstance(x,list)},
                   'B_eligible_frames':values['eligible'],'independent_missing_frames':values['missing']}
            for scope,values in outcomes.items()}


def as_score(result,method):
    return {**result,'rows':[{**r,'improvement':r['comparisons'][method]['improvement']} for r in result['rows']]}


def train(results,method):
    sets = [as_score(r,method)['rows'] for r in results]
    if all(len({o['safe'] for o in rows})==2 for rows in sets):
        return yaw.train_threshold(sets)
    scores = sorted({r['improvement'] for rows in sets for r in rows})
    if len({r['safe'] for rows in sets for r in rows})<2:
        return dict(selected=None,reason='development_does_not_contain_both_classes')
    candidates = []
    for cut in (scores[0]-1,*[(a+b)/2 for a,b in zip(scores,scores[1:])],scores[-1]+1,0.):
        tests = [yaw.test_threshold(rows,cut) for rows in sets]
        safe,unsafe = [float(np.mean([t[key] for t in tests if t[key] is not None]))
                       for key in ('safe_retention','unsafe_rejection')]
        candidates.append(dict(threshold=cut,mean_safe_retention=safe,
            mean_unsafe_rejection=unsafe,mean_balanced_accuracy=(safe+unsafe)/2))
    optimum = max(candidates,key=lambda r:(r['mean_balanced_accuracy'],r['mean_safe_retention'],-r['threshold']))
    return dict(selected=optimum,candidates=candidates,scope='cycle_balanced_per_available_class')


def all_paths(output,protocol):
    paths = {}
    for case in protocol['cases']:
        folder = output/f'seed-{case["seed"]}'
        seal = prior.read_json(folder/'sealed-acquisition.json')
        item = list(map(Path,seal['paths']))
        assert prior.link.sha(item[-1])==seal['sensor_sha256']
        assert prior.link.sha(item[-2]/'trace.csv')==seal['estimate_sha256']
        paths[case['seed']] = item
    return paths


def main(output):
    before = paired.workspace_snapshot()
    protocol = prior.read_json(HERE/'protocol.json')
    seal = prior.read_json(output/'acquisition-frozen.json')
    assert protocol==seal['protocol']
    assert all(prior.link.sha(Path(path))==h for path,h in seal['files'].items())
    paths = all_paths(output,protocol)
    code_files = [Path(__file__),HERE/'protocol.json',HERE/'tilt_source.py',Path(lateral.__file__)]
    frozen = {str(p):prior.link.sha(p) for p in code_files}
    prior.write_json(output/'comparison-frozen.json',frozen)
    derived = {seed:output/f'seed-{seed}'/'sensor-comparison' for seed in paths}
    blind_seals = {}
    with prior.estimation_guard():
        for seed,item in paths.items():
            print('Blind comparison',seed,flush=True)
            derived[seed].mkdir()
            blind(seed,item,derived[seed],protocol)
            blind_seals[seed] = prior.link.sha(derived[seed]/'blind.json')
    _,_,_,base,scenario = earlier.capture_plan()

    def score(case):
        seed = case['seed']
        config,data,source,_,_,_ = paths[seed]
        test = dict(scenario,seed=seed,event=[case['load_at_s'],*scenario['event'][1:]])
        metrics = paired.score_load(source,data,config,test,protocol['plant_policy'],base['thresholds'])
        b = prior.read_json(derived[seed]/'blind.json')
        assert b['correction_sha256']==prior.link.sha(derived[seed]/'correction.csv.gz')
        # The common scorer predates sidecar-specific skip counters.
        b['skipped'] = [{'reason':k,'count':v} for k,v in b['skipped'].items()]
        result = yaw.label(b,metrics['event'],10.)
        result.update(bank=case['bank'], corrections=score_signals(derived[seed],data,case['bank'],protocol),
                      calibration=b['calibration'],sample_counts=b['counts'],nominal_offers=b['nominal_offers'],
                      event=metrics['event'],cohort=case['cohort'])
        return result

    development = [score(case) for case in protocol['cases'] if case['cohort']=='development']
    calibration = {mode:train(development,mode) for mode in MODES}
    prior.write_json(output/'trained-thresholds.json',calibration)
    threshold_hash = prior.link.sha(output/'trained-thresholds.json')
    held_out = [score(case) for case in protocol['cases'] if case['cohort']=='held_out']
    limits = {}
    for mode in MODES:
        if calibration[mode]['selected'] is None:
            limits[mode] = dict(threshold=None,meets_held_out=False,reason=calibration[mode]['reason'])
            continue
        cutoff = calibration[mode]['selected']['threshold']
        compare = lambda cases:[yaw.summary_row(as_score(c,mode),cutoff,protocol,'nominal_proposal') for c in cases]
        h = compare(held_out)
        limits[mode] = dict(threshold=cutoff,development=compare(development),held_out=h,meets_held_out=all(r['passes'] for r in h))
    for seed,digest in blind_seals.items():
        assert prior.link.sha(derived[seed]/'blind.json')==digest
    assert prior.link.sha(output/'trained-thresholds.json')==threshold_hash
    assert all(prior.link.sha(Path(path))==h for path,h in frozen.items())
    assert before==paired.workspace_snapshot()
    prior.write_json(output/'scored-candidates.json',development+held_out)
    prior.write_json(output/'summary.json',dict(scores=limits,cases=[{k:v for k,v in r.items() if k!='rows'}
                    for r in development+held_out],sealed_before_reference=True,diagnostic_updates=0,UI_M6_locked=True))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
