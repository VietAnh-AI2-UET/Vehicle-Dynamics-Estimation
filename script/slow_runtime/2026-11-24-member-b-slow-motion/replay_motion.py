"""Replay the recorded sensor stream and authenticate when M6 values arrive."""

import csv
from collections import Counter
import gzip
import hashlib
import json
from pathlib import Path
import sys

from motion import Accepted, CHANNELS, MODES, Motion


HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent/'2026-11-23-member-b-ac07-kus-joint'
sys.path.insert(0,str(PREVIOUS))
from capture_joint import paired, plans as previous_plans, prior
from run_profile import causal
from tilt_source import TiltJoin, read_tilt, tick
from track import encode


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    root = (HERE/plan['source']).resolve()
    assert prior.link.sha(root/'summary.json')==plan['source_summary_sha256']
    assert prior.link.sha(root/'all-estimates-sealed.json')==plan['source_seals_sha256']
    return plan,root


def accepted_from(row, state, entry, identity, stamp, tilt):
    assert entry['tick']==stamp and entry['sequence']==int(state['profile_updates'])
    assert entry['packet_sha256']==state['packet_sha256']==row['packet_sha256']
    assert state['gate_open']==row['gate_open']=='True' and state['profile_updated']=='True'
    assert row['upstream_M6_locked']=='True' and row['m3_parameter_version']=='0'
    support = entry['support']
    assert tuple(support['clock_epoch_identity'])==identity
    assert support['earliest_dynamic_source_tick']<=support['window_start_tick']<=stamp
    assert support['gate_expiry']==float(row['valid_until_t'])>=float(row['t'])
    assert tilt and (tilt.source,tilt.arrival,tilt.expiry)==(
        support['newest_tilt'],support['newest_tilt_arrival'],support['newest_tilt_expiry'])
    body = {k:v for k,v in entry.items() if k!='id'}
    assert hashlib.sha256(encode(body).encode('utf-8')).hexdigest()==entry['id']==state['profile_region_id']
    region = entry['region']
    cf,cr = region['value']
    assert [cf,cr]==[float(state['profile_Cf_m']),float(state['profile_Cr_m'])]
    return Accepted(stamp,entry['sequence'],identity,cf,cr,region['best_rho_m2'])


def replay(case, original, output, plan, sensor_config):
    source_case = original/case
    output.mkdir(parents=True)
    seal = prior.read_json(original/'all-estimates-sealed.json')[str(source_case)]['point']
    capture = prior.read_json(source_case/'capture-seal.json')
    assert all(prior.link.sha(Path(p))==h for p,h in seal['hashes'].items())
    assert all(prior.link.sha(Path(p))==h for p,h in capture['files'].items())
    source = Path(capture['source'])
    folder = source_case/'m6-isolated'
    with gzip.open(folder/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        updates = {z['tick']:z for z in map(json.loads,f)}
    assert len(updates)==seal['updates']
    nominal = prior.NominalVehicleParameters(**prior.read_json(source/'runtime.json')['nominal'])
    join = TiltJoin(read_tilt(Path(capture['sensor']),sensor_config),{'samples':100,'expiry_s':220.})
    engine = Motion(nominal,prior.PERIOD)
    counts = Counter()
    warmup = tick(plan['warmup_s'])
    destination = output/'trace.csv.gz'
    columns = ['t','gate_open','reason','score_valid','reset','applied_version','accepted_version',
               'applied_source_t','applied_age_s','speed_source_t','tilt_source_t','tilt_arrival_t',
               'tilt_valid_until_t','packet_sha256']
    columns += [mode+'_'+channel for mode in (*MODES,'B') for channel in CHANNELS]
    with (prior.estimation_guard(), (source/'trace.csv').open(encoding='utf-8',newline='') as baseline,
          (folder/'trace.csv').open(encoding='utf-8',newline='') as estimate,
          gzip.open(source/'packets.jsonl.gz','rt',encoding='utf-8') as packets,
          gzip.open(destination,'xt',encoding='utf-8',newline='',compresslevel=3) as f):
        out = csv.DictWriter(f,fieldnames=columns)
        out.writeheader()
        for stamp,(row,m6,line) in enumerate(zip(csv.DictReader(baseline),csv.DictReader(estimate),packets,strict=True)):
            assert row['t']==m6['t'] and tick(float(row['t']))==stamp
            assert row['packet_sha256']==m6['packet_sha256']==hashlib.sha256(line.encode('utf-8')).hexdigest()
            record = json.loads(line)
            p,d = record['packet'],record['decision']
            s = p['sample']
            raw, x = s['raw'],p['estimate']
            frame = raw['frame_id']
            identity = (frame['session_id'],frame['sensor_epoch'],s['m3_epoch'],p['clock_id'])
            assert frame['cycle_id']==stamp and raw['t']==float(row['t'])
            assert p['clock_id']==sensor_config['capture_clock']
            assert d['m6_locked'] and x['m6_locked'] and not d['learning_allowed'] and x['parameter_version']==0
            assert d['gate_open']==(row['gate_open']=='True')==(m6['gate_open']=='True')
            engine.bind(identity)
            tilt,_,tilt_status = join.step(stamp,frame['sensor_epoch'],None)
            qualified = causal.lateral.qualified_packet(record,row,nominal)
            candidate = updates.get(stamp)
            assert bool(candidate)==(m6['profile_updated']=='True')
            counts['frames'] += 1
            counts['gate_open'] += d['gate_open']
            counts['receipts'] += candidate is not None
            active = engine.accepted
            fields = dict(t=row['t'],gate_open=row['gate_open'],reset=False,score_valid=False,
                accepted_version=candidate['sequence'] if candidate else '',
                applied_version=active.version if active else 0,
                applied_source_t=active.tick*prior.PERIOD if active else '',
                applied_age_s=(stamp-active.tick)*prior.PERIOD if active else '',
                packet_sha256=row['packet_sha256'])
            if qualified is None or tilt is None or qualified['speed']<=plan['minimum_speed_mps']:
                engine.reset()
                reason = ('B_unqualified' if qualified is None else tilt_status if tilt is None else 'speed_below_domain')
                assert candidate is None
            else:
                assert tilt.source<=tilt.arrival<=stamp<=tilt.expiry and qualified['identity']==identity
                steer = qualified['values'][0]
                speed = qualified['speed']
                gravity = tilt.gravity
                initial = (x['vy']['value'],x['yaw']['value'])
                assert all(v is not None for v in initial)
                reset = engine.state is None
                values = engine.output(stamp,steer,speed,gravity,initial)
                valid = stamp-engine.start>=warmup
                reason = 'common' if valid else 'warmup'
                fields.update(score_valid=valid,reset=reset,speed_source_t=raw['ego']['v']['source_t'],
                    tilt_source_t=tilt.source*prior.PERIOD,tilt_arrival_t=tilt.arrival*prior.PERIOD,
                    tilt_valid_until_t=tilt.expiry*prior.PERIOD)
                for mode,y in zip(MODES,values,strict=True):
                    fields.update({mode+'_'+key:v for key,v in zip(CHANNELS,y,strict=True)})
                fields.update(B_r=initial[1],B_vy=initial[0],B_ay_corr=x['ay_corr']['value'])
                counts['resets'] += reset
                if candidate:
                    engine.receive(accepted_from(row,m6,candidate,identity,stamp,tilt),stamp)
                engine.advance(steer,speed,gravity)
            counts[reason] += 1
            counts['common_open'] += fields['score_valid'] and d['gate_open']
            out.writerow(dict(fields,reason=reason))
    assert counts['frames']==seal['frame_count']==capture['frames']
    assert counts['receipts']==len(updates)
    prior.write_json(output/'sealed.json',dict(sha256=prior.link.sha(destination),counts=dict(counts),
                    original_trace_sha256=prior.link.sha(folder/'trace.csv'),all_input_packets_checked=True))
