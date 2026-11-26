"""Replay whole-parameter holds and disjoint confirmation side by side."""

from collections import Counter
import csv
from dataclasses import replace
import gzip
import json

from capture_confirm import prior
from guarded_motion import GuardedMotion
from motion import CHANNELS
from replay_motion import tick
from validation import disjoint, offered_kind, predict, METRICS


ELIGIBLE = ('profile_used','nominal_compatible')


class Confirmation:
    def __init__(self, settings, limits):
        self.pending = None
        self.kind = None
        self.expiry = tick(settings['pending_expiry_s'])
        self.limits = limits
        self.count = 0

    def clear(self):
        self.pending = None

    def expire(self, stamp):
        if self.pending is not None and stamp-self.pending['value'].tick>self.expiry:
            self.clear()
            return True
        return False

    def check(self, offer, kind, rows, nominal, fit):
        stamp = offer['value'].tick
        if kind not in ELIGIBLE:
            self.clear()
            return dict(reason=kind),None
        if self.pending is None:
            self.pending,self.kind=offer,kind
            return dict(reason='proposal_staged'),None
        if not disjoint(self.pending,offer):
            return dict(reason='awaiting_disjoint_source'),None
        proposed,prior_kind=self.pending,self.kind
        stats=predict(proposed,offer,rows,nominal,fit,prior_kind)
        self.pending,self.kind=offer,kind
        failures=[k for k in METRICS if stats is not None and stats[k]>self.limits[k]]
        event=dict(proposed_tick=proposed['value'].tick,validated_tick=stamp,
                   proposed_oldest_tick=proposed['support']['earliest_dynamic_source_tick'],
                   validation_oldest_tick=offer['support']['earliest_dynamic_source_tick'],statistics=stats,
                   failed_metrics=failures)
        if stats is None or failures:
            return dict(event,reason='validation_unavailable' if stats is None else 'validation_failed'),None
        self.count+=1
        value=replace(proposed['value'],tick=stamp,version=self.count)
        return dict(event,reason='confirmed',published_version=value.version), (value,proposed['region'])


def replay(output,frames,nominal,experiment,conf,guard,calibration,limits,warmup):
    output.mkdir(parents=True)
    edge=GuardedMotion(nominal,guard,calibration['loss_cutoff'])
    delayed=GuardedMotion(nominal,guard,calibration['loss_cutoff'])
    logic=Confirmation(conf,limits)
    modes={'edge':edge,'confirmed':delayed}
    warmup=tick(warmup)
    counters=Counter()
    file=output/'motion.csv.gz'
    ledger=output/'validation.jsonl'
    fields=['t','gate_open','score_valid','offer','decision']
    fields += [f'{m}_{k}' for m in modes for k in (*CHANNELS,'version','rho','source_t')]
    with (gzip.open(file,'xt',encoding='utf-8',newline='',compresslevel=3) as f,
          ledger.open('x',encoding='utf-8') as proofs):
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        for stamp,row in enumerate(frames):
            before=delayed.identity
            for model in modes.values():
                model.bind(row['identity'])
                model.for_tick(stamp)
            if before!=delayed.identity:
                logic.clear()
            if logic.expire(stamp):
                counters['expired_pending']+=1
            out=dict(t=row['t'],gate_open=row['gate'],score_valid=False)
            if 'init' not in row:
                assert 'offer' not in row
                for model in modes.values():
                    if row['tilt_status']!='qualified_tilt':
                        model.reject_tilt()
                    model.reset()
                logic.clear()
            for mode,model in modes.items():
                last=model.accepted
                out.update({mode+'_version':last.version if last else 0,
                            mode+'_source_t':last.tick*prior.PERIOD if last else '',mode+'_rho':model.rho[2]})
                if 'init' in row:
                    y=model.output(stamp,row['steer'],row['speed'],row['g'],row['init'])[2]
                    out.update({mode+'_'+c:x for c,x in zip(CHANNELS,y,strict=True)})
            if 'init' in row:
                assert edge.start==delayed.start
                out['score_valid']=stamp-delayed.start>=warmup
                offer=row.get('offer')
                if offer:
                    assert row['gate']
                    kind=offered_kind(offer,guard,calibration)
                    out['offer']=kind
                    if kind in ELIGIBLE:
                        edge.accept_profile(offer['value'],offer['region'],stamp)
                        counters['edge_updates']+=1
                    record,accepted=logic.check(offer,kind,frames,nominal,experiment['fit'])
                    counters[record['reason']]+=1
                    out['decision']=record['reason']
                    if accepted:
                        value,region=accepted
                        assert value.tick==stamp and record['validation_oldest_tick']>record['proposed_tick']
                        delayed.accept_profile(value,region,stamp)
                    proofs.write(json.dumps(dict(tick=stamp,offered_kind=kind,packet_sha256=row['sha'],**record),
                                            allow_nan=False)+'\n')
                for model in modes.values():
                    model.for_tick(stamp+1)
                    model.advance(row['steer'],row['speed'],row['g'])
            writer.writerow(out)
    prior.write_json(output/'sealed.json',dict(frames=len(frames),counts=dict(counters),
         sha256=prior.link.sha(file),ledger_sha256=prior.link.sha(ledger),UI_M6_locked=True))
