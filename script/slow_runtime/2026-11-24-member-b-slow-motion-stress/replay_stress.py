"""Replay identical M6 point updates across four causal motion policies."""

from collections import Counter
import csv
import gzip
import hashlib
import json
from pathlib import Path

from capture_stress import prior
from guarded_motion import GuardedMotion, MODES
from motion import CHANNELS
from replay_motion import accepted_from, causal, TiltJoin, read_tilt, tick


def replay(folder, sensor_config, schedule, settings, calibration):
    capture = prior.read_json(folder/'capture-seal.json')
    m6 = folder/'m6-isolated'
    sealed = prior.read_json(m6/'sealed.json')
    assert all(prior.link.sha(Path(p))==h for p,h in dict(capture['files'],**sealed['hashes']).items())
    source = Path(capture['source'])
    nominal = prior.NominalVehicleParameters(**prior.read_json(source/'runtime.json')['nominal'])
    model = GuardedMotion(nominal,settings,calibration['loss_cutoff'])
    sensor = TiltJoin(read_tilt(Path(capture['sensor']),sensor_config),{'samples':100,'expiry_s':220.})
    with gzip.open(m6/'updates.jsonl.gz','rt',encoding='utf-8') as f:
        arrivals = {r['tick']:r for r in map(json.loads,f)}
    assert len(arrivals)==sealed['updates']
    save = folder/'motion.csv.gz'
    count = Counter()
    warm = tick(schedule['warmup_s'])
    fields = ['t','gate_open','score_valid','reason','guard_reason','applied_rho','applied_version','applied_source_t',
              'accepted_version','accepted_guard_reason','tilt_source_t','tilt_arrival_t','tilt_valid_until_t','packet_sha256']
    fields.extend(mode+'_'+channel for mode in MODES for channel in CHANNELS)
    with (prior.estimation_guard(), (source/'trace.csv').open(encoding='utf-8',newline='') as b,
          (m6/'trace.csv').open(encoding='utf-8',newline='') as slow,
          gzip.open(source/'packets.jsonl.gz','rt',encoding='utf-8') as packets,
          gzip.open(save,'xt',encoding='utf-8',newline='',compresslevel=3) as motion):
        out = csv.DictWriter(motion,fieldnames=fields)
        out.writeheader()
        for stamp,(row,m,line) in enumerate(zip(csv.DictReader(b),csv.DictReader(slow),packets,strict=True)):
            record = json.loads(line)
            p,d = record['packet'],record['decision']
            sample,x = p['sample'],p['estimate']
            raw = sample['raw']
            f = raw['frame_id']
            identity = (f['session_id'],f['sensor_epoch'],sample['m3_epoch'],p['clock_id'])
            assert row['t']==m['t'] and float(row['t'])==raw['t'] and stamp==f['cycle_id']==tick(raw['t'])
            assert row['packet_sha256']==m['packet_sha256']==hashlib.sha256(line.encode('utf-8')).hexdigest()
            assert d['gate_open']==(row['gate_open']=='True')==(m['gate_open']=='True')
            assert d['m6_locked'] and x['m6_locked'] and not d['learning_allowed'] and x['parameter_version']==0
            assert identity[-1]==sensor_config['capture_clock']
            model.bind(identity)
            tilt,_,status = sensor.step(stamp,f['sensor_epoch'],None)
            if tilt is None:
                model.reject_tilt()
            model.for_tick(stamp)
            v = model.accepted
            candidate = arrivals.get(stamp)
            assert bool(candidate)==(m['profile_updated']=='True')
            result = dict(t=row['t'],gate_open=d['gate_open'],score_valid=False,
                guard_reason=model.guard_reason,applied_rho=model.rho[2],
                applied_version=v.version if v else 0,applied_source_t=v.tick*prior.PERIOD if v else '',
                accepted_version=candidate['sequence'] if candidate else '',packet_sha256=row['packet_sha256'])
            qual = causal.lateral.qualified_packet(record,row,nominal)
            if qual is None or tilt is None or qual['speed']<=schedule['minimum_speed_mps']:
                assert candidate is None
                model.reset()
                reason = 'B_unqualified' if qual is None else status if tilt is None else 'speed_below_domain'
            else:
                assert qual['identity']==identity and tilt.source<=tilt.arrival<=stamp<=tilt.expiry
                speed,g,steer = qual['speed'],tilt.gravity,qual['values'][0]
                values = model.output(stamp,steer,speed,g,(x['vy']['value'],x['yaw']['value']))
                valid = stamp-model.start>=warm
                reason = 'common' if valid else 'warmup'
                result.update(score_valid=valid,tilt_source_t=tilt.source*prior.PERIOD,
                    tilt_arrival_t=tilt.arrival*prior.PERIOD,tilt_valid_until_t=tilt.expiry*prior.PERIOD)
                for mode,row_values in zip(MODES,values,strict=True):
                    result.update({mode+'_'+channel:y for channel,y in zip(CHANNELS,row_values,strict=True)})
                if candidate:
                    model.accept_profile(accepted_from(row,m,candidate,identity,stamp,tilt),candidate['region'],stamp)
                    result['accepted_guard_reason'] = model.guard_reason
                model.for_tick(stamp+1)
                model.advance(steer,speed,g)
            out.writerow(dict(result,reason=reason))
            count.update(frames=1,arrivals=candidate is not None)
            count[reason] += 1
    assert count['frames']==capture['frames']==sealed['frame_count']
    assert count['arrivals']==len(arrivals)
    prior.write_json(folder/'motion-sealed.json',dict(sha256=prior.link.sha(save),counts=dict(count)))
