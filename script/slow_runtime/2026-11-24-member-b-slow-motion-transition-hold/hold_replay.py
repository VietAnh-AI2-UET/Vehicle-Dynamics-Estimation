"""Apply accepted post-confirmation evidence in a separate motion replay."""

from collections import Counter
import csv
from dataclasses import replace
import gzip
import json
from pathlib import Path

from capture_hold import prior
from confirm import ELIGIBLE
from guarded_motion import GuardedMotion
from motion import CHANNELS
from replay_motion import tick
from score_regime import decisions
from transition import Draft, TransitionHold


def read_drafts(folder, frames):
    decision = decisions(folder)
    drafts = {}
    with (folder/'parameter-receipts.jsonl').open(encoding='utf-8') as stream:
        for receipt in map(json.loads, stream):
            index = receipt['commit_tick']
            proof = receipt['confirmation']
            assert proof['validated_tick'] == index and decision[index]['reason'] == 'confirmed'
            assert all(decision[index][k] == v for k,v in proof.items())
            point = receipt['source_region']
            stamp = point['tick']
            offer = frames[stamp]['offer']
            assert proof['proposed_tick'] == stamp and frames[stamp]['sha'] == point['packet_sha256']
            assert offer['region'] == point['region'] and offer['support'] == point['support']
            assert proof['validation_oldest_tick'] > stamp
            kind = decision[stamp]['offered_kind']
            assert kind in ELIGIBLE
            drafts[index] = Draft(offer['value'], offer['region'], kind, proof)
    assert set(drafts) == {i for i,record in decision.items() if record['reason'] == 'confirmed'}
    return drafts, decision


def replay(target, source, control, frames, nominal, settings, chosen, conf, guard, calibration, fit, warmup):
    target.mkdir(parents=True)
    drafts, decisions_by_tick = read_drafts(control, frames)
    model = GuardedMotion(nominal, guard, calibration['loss_cutoff'])
    logic = TransitionHold(settings, chosen, conf['pending_expiry_s'])
    base = prior.read_json(source/'capture-seal.json')
    trace = Path(base['source'])/'trace.csv'
    warm = tick(warmup)
    counters = Counter()
    version = 0
    motion, validation, stages = (target/key for key in ('motion.csv.gz','validation.jsonl','transition-observations.jsonl'))
    with ((trace.open(encoding='utf-8', newline='')) as raw,
          gzip.open(control/'motion.csv.gz','rt',encoding='utf-8',newline='') as old,
          gzip.open(motion,'xt',encoding='utf-8',newline='',compresslevel=3) as out,
          validation.open('x',encoding='utf-8') as receipts,
          stages.open('x',encoding='utf-8') as log):
        reader = csv.DictReader(old)
        writer = csv.DictWriter(out, fieldnames=reader.fieldnames)
        writer.writeheader()
        records = zip(frames, csv.DictReader(raw), reader, strict=True)
        for stamp, (row, mc, original) in enumerate(records):
            assert row['sha'] == mc['packet_sha256'] and mc['t'] == original['t']
            assert row['gate'] == (mc['gate_open']=='True') == (original['gate_open']=='True')
            model.bind(row['identity'])
            model.for_tick(stamp)
            if 'init' not in row:
                if row['tilt_status'] != 'qualified_tilt':
                    model.reject_tilt()
                model.reset()
            last = model.accepted
            published = dict(original, confirmed_version=last.version if last else 0,
                             confirmed_source_t=last.tick*prior.PERIOD if last else '', confirmed_rho=model.rho[2])
            if 'init' in row:
                value = model.output(stamp, row['steer'], row['speed'], row['g'], row['init'])[2]
                published.update({f'confirmed_{k}':v for k,v in zip(CHANNELS,value,strict=True)})
                assert (stamp-model.start >= warm) == (original['score_valid']=='True')
            else:
                assert original['score_valid']=='False'
                published.update({f'confirmed_{k}':'' for k in CHANNELS})

            notes, released = logic.step(frames, stamp, drafts.get(stamp), decisions_by_tick.get(stamp), mc, nominal, fit)
            for note in notes:
                counters[note['reason']] += 1
                log.write(json.dumps(note, allow_nan=False)+'\n')
            published['decision'] = notes[-1]['reason'] if notes else ''
            if released:
                pending, proof = released
                version += 1
                model.accept_profile(replace(pending.value, tick=stamp, version=version), pending.region, stamp)
                kind = decisions_by_tick[pending.value.tick]['offered_kind']
                assert model.guard_reason == kind
                record = dict(reason='confirmed', tick=stamp, offered_kind=kind, packet_sha256=row['sha'],
                    evaluation_mode='transition_hold', proposed_tick=pending.value.tick,
                    proposed_oldest_tick=pending.confirmation['proposed_oldest_tick'], validated_tick=stamp,
                    validation_start_tick=proof['start_tick'], validation_oldest_tick=proof['oldest_tick'],
                    validation_frames=proof['frames'], published_version=version, statistics=proof['metrics'],
                    initial_confirmation=pending.confirmation, transition_proof=proof)
                receipts.write(json.dumps(record, allow_nan=False)+'\n')
            if 'init' in row:
                model.for_tick(stamp+1)
                model.advance(row['steer'], row['speed'], row['g'])
            writer.writerow(published)
    prior.write_json(target/'sealed.json', dict(frames=len(frames), counts=dict(counters), UI_M6_locked=True))
    assert counters['released'] == version
    return {str(p):prior.link.sha(p) for p in (motion,validation,stages,target/'sealed.json')}
