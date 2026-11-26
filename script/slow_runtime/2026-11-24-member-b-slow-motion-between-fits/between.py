"""Schedule additional provisional confirmations without granting publication authority."""

from collections import Counter
from dataclasses import replace

from confirm import ELIGIBLE
from early import EarlyConfirmation
from regime import regions_overlap
from replay_motion import tick
from sequential import SequentialHold
from short_window import tail
from transition import Draft, eligible
from validation import disjoint, predict


def provisional(offer, kind, comparison, stamp, frames, nominal, fit, duration, limits):
    end = replace(offer['value'],tick=stamp)
    view = tail(dict(offer,value=end),frames,duration)
    if view is None or not disjoint(offer,view):
        return 'unavailable',None
    if not regions_overlap(offer['region'],comparison['region']):
        return 'regions_separated',None
    stats = predict(offer,view,frames,nominal,dict(fit,window_s=duration),kind)
    if stats is None or any(stats[name]>bound for name,bound in limits.items()):
        return 'residual_not_qualified',None
    support = view['support']
    report = dict(reason='provisionally_confirmed',evaluation_mode='between_fits',validated_tick=stamp,
        proposed_tick=offer['value'].tick,proposed_oldest_tick=offer['support']['earliest_dynamic_source_tick'],
        validation_oldest_tick=support['earliest_dynamic_source_tick'],validation_start_tick=support['window_start_tick'],
        validation_frames=tick(duration)+1,statistics=stats,comparison_tick=comparison['value'].tick,
        comparison_oldest_tick=comparison['support']['earliest_dynamic_source_tick'])
    return 'ready',Draft(offer['value'],offer['region'],kind,report)


def stream(frames, nominal, settings, classifier, ordinary, period, max_compare_age):
    logic = EarlyConfirmation(settings.conf,settings.limits,settings.duration,settings.veto,settings.early,settings.multiplier)
    scheduled = {}
    seen = set()
    counter = Counter()
    identity = None
    latest = None
    stamps = set()
    for stamp,row in enumerate(frames):
        if identity!=row['identity']:
            identity = row['identity']
            latest = None
            logic.clear()
        if logic.expire(stamp):
            latest = None
        if 'init' not in row:
            logic.clear()
            latest = None
        offer = row.get('offer')
        if offer is not None:
            kind = classifier.kind(offer,settings.guard,settings.calibration)
            report,_ = logic.check(offer,kind,frames,nominal,settings.experiment['fit'])
            check = dict(tick=stamp,offered_kind=kind,packet_sha256=row['sha'],**report)
            assert check==ordinary[stamp], (stamp,check,ordinary[stamp])
            stamps.add(stamp)
            latest = offer if kind in ELIGIBLE and report['reason'] not in (
                'pending_cancelled_model_change','source_before_change_fence') else None
            continue
        waiting = logic.pending
        if period is None or waiting is None or stamp%tick(period) or not eligible(row,identity):
            continue
        p = waiting['value'].tick
        if stamp-p<=tick(settings.duration) or p in seen:
            continue
        if latest is None or not p<latest['value'].tick<stamp or stamp-latest['value'].tick>tick(max_compare_age):
            counter['no_recent_comparison'] += 1
            continue
        status, ready = provisional(waiting,logic.kind,latest,stamp,frames,nominal,settings.experiment['fit'],
                                    settings.duration,settings.limits)
        counter[status] += 1
        if ready is not None:
            seen.add(p)
            scheduled[stamp] = ready
    assert stamps==set(ordinary)
    return scheduled,dict(counter)


def choose(results, cadence):
    dense = cadence['dense_period_s']
    expected = results[dense]
    if not expected:
        return None
    allowed = tick(cadence['max_development_lateness_s'])
    for period in cadence['candidate_period_s']:
        other = results[period]
        if all(k in other and 0<=other[k]-reference<=allowed for k,reference in expected.items()):
            return period
    return dense


class BetweenFitsHold(SequentialHold):
    def __init__(self,settings,fixed,pending_seconds,short,calibration):
        super().__init__(settings,fixed,pending_seconds,short,calibration)
        self.published_proposals = set()

    def step(self,frames,now,incoming,decision,mc,nominal,fit):
        details = []
        waiting = self.pending
        if (waiting is not None and waiting.confirmation.get('evaluation_mode')=='between_fits' and decision and
                decision.get('proposed_tick')==waiting.value.tick and
                decision['reason'] in ('validation_failed','validation_unavailable')):
            details.append(dict(tick=now,reason='upstream_veto',provisional_tick=waiting.stamp,proposed_tick=waiting.value.tick))
            self.pending = None
        if incoming is not None and incoming.value.tick in self.published_proposals:
            details.append(dict(tick=now,reason='duplicate_draft',provisional_tick=incoming.stamp,
                                proposed_tick=incoming.value.tick))
            incoming = None

        gate = frames[now]['gate']
        supplemental = incoming is not None and incoming.confirmation.get('evaluation_mode')=='between_fits'
        if supplemental and not gate:
            notes,released = super().step(frames,now,None,decision,mc,nominal,fit)
            details.extend(notes)
            assert decision is None and incoming.stamp==now and eligible(frames[now],incoming.value.identity)
            if self.pending is not None:
                status = 'busy'
            elif self.rule is None:
                status = 'no_development_rule'
            else:
                self.pending = incoming
                self.last_probe = None
                status = 'staged'
            details.append(dict(tick=now,reason=status,provisional_tick=incoming.stamp,proposed_tick=incoming.value.tick))
        else:
            notes,released = super().step(frames,now,incoming,decision,mc,nominal,fit)
            details.extend(notes)
        if released is not None:
            self.published_proposals.add(released[0].value.tick)
        return details,released
