"""Use a shorter confirmation tail while preserving the full proposal support."""

from collections import defaultdict

from capture_short import prior
from confirm import Confirmation, ELIGIBLE
from validation import disjoint, offered_kind, predict, limits
from replay_motion import tick


def tail(offer, frames, duration):
    last=offer['value'].tick
    start=last-tick(duration)
    if start<offer['support']['window_start_tick']:
        raise ValueError('the confirmation tail must be inside the captured support')
    if start<0:
        return None
    rows=frames[start:last+1]
    if len(rows)!=tick(duration)+1 or any(
            'channels' not in r or r['identity']!=offer['value'].identity for r in rows):
        return None
    s=dict(offer['support'],window_start_tick=start,earliest_dynamic_source_tick=min(r['oldest'] for r in rows))
    return dict(offer,support=s)


class ShortConfirmation(Confirmation):
    def __init__(self, settings, thresholds, duration):
        super().__init__(settings,thresholds)
        self.duration=duration

    def check(self,offer,kind,frames,nominal,fit):
        if kind not in ELIGIBLE:
            return super().check(offer,kind,frames,nominal,fit)
        short=tail(offer,frames,self.duration)
        if short is None:
            return dict(reason='short_tail_unavailable'),None
        record,value=super().check(short,kind,frames,nominal,dict(fit,window_s=self.duration))
        # Future-window cropping must never relabel the original support of
        # an offer that is staged now and may become a proposal later.
        if self.pending is short:
            self.pending=offer
        if 'validated_tick' in record:
            record['validation_start_tick']=short['support']['window_start_tick']
            record['validation_frames']=tick(self.duration)+1
        return record,value


def train(dataset, settings, guard, experiment, calibration, duration):
    groups=defaultdict(list)
    validate=dict(experiment['fit'],window_s=duration)
    for name,nominal,frames,event in dataset:
        proposals=[r['offer'] for r in frames if 'offer' in r and
                   r['offer']['support']['earliest_dynamic_source_tick']>=event]
        accepted=[(p,offered_kind(p,guard,calibration)) for p in proposals]
        for i,(later,kind) in enumerate(accepted):
            if kind not in ELIGIBLE:
                continue
            future=tail(later,frames,duration)
            if future is None:
                continue
            end=later['value'].tick
            for offer,previous_kind in accepted[:i]:
                if (previous_kind not in ELIGIBLE or end-offer['value'].tick>tick(settings['pending_expiry_s'])
                        or not disjoint(offer,future)):
                    continue
                stats=predict(offer,future,frames,nominal,validate,previous_kind)
                if stats:
                    groups[(name,(end-event)//tick(settings['training_block_s']))].append(stats)
    learned=limits(groups,settings)
    assert {g['cluster'][0] for g in learned['blocks']}=={v[0] for v in dataset}
    return learned
