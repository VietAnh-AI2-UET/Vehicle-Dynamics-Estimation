"""Prefer a newer ordinary confirmation without extending the pending lifetime."""

from between import BetweenFitsHold
from confirm import ELIGIBLE
from transition import eligible


class RenewedConfirmation(BetweenFitsHold):
    def __init__(self,settings,fixed,pending_seconds,short,calibration):
        super().__init__(settings,fixed,pending_seconds,short,calibration)
        self.first_staged = None

    def step(self,frames,now,incoming,decision,mc,nominal,fit):
        before = self.pending
        first = self.first_staged
        details = []
        renewed = False
        if before is not None:
            assert first is not None
            if first < before.stamp and now-first > self.maximum_age:
                details.append(dict(tick=now,reason='expired',provisional_tick=before.stamp,
                                    proposed_tick=before.value.tick,first_staged_tick=first))
                self.pending = None
            elif (incoming is not None and incoming.value == before.value and
                  before.confirmation.get('evaluation_mode')=='between_fits' and
                  incoming.confirmation.get('evaluation_mode')!='between_fits' and before.stamp < incoming.stamp == now and
                  now-first<=self.maximum_age and now-before.value.tick<=self.proposal_age and
                  decision and decision['reason']=='confirmed' and decision['offered_kind'] in ELIGIBLE and
                  decision['proposed_tick']==incoming.value.tick and
                  eligible(frames[now],incoming.value.identity) and frames[now]['gate'] and
                  mc['state_qualified']=='True' and bool(mc.get('valid_until_t')) and
                  float(frames[now]['t'])<=float(mc['valid_until_t'])):
                renewed = True
                details.append(dict(tick=now,reason='upstream_veto',cause='newer_ordinary_confirmation',
                    provisional_tick=before.stamp,proposed_tick=before.value.tick,
                    replacement_tick=now,first_staged_tick=first))
                self.pending = None
                self.last_probe = None
        notes,released = super().step(frames,now,incoming,decision,mc,nominal,fit)
        if self.pending is None:
            self.first_staged = None
        elif renewed or self.pending is before:
            self.first_staged = first
        else:
            self.first_staged = self.pending.stamp
        if renewed:
            assert released is None and self.pending is incoming
        return details+notes,released
