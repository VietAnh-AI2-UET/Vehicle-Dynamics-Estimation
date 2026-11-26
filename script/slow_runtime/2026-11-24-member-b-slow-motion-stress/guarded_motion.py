"""Isolated diagnostic option for selecting the archived inertia point."""

import numpy as np

from capture_stress import prior
from motion import Motion


MODES = ('nominal','learned','guarded','learned_rho')


def evidence(region, loss_cutoff, maximum_span):
    lo,hi = region['rho_range_m2']
    if lo<=region['grid_min_m2']+1e-12 or hi>=region['grid_max_m2']-1e-12:
        return 'grid_edge'
    if hi-lo>maximum_span:
        return 'profile_wide'
    excess = region['excess_loss_at_nominal']
    if excess is None or not np.isfinite(excess):
        return 'nominal_evidence_missing'
    if excess<=loss_cutoff:
        return 'nominal_compatible'
    return 'profile_used'


class GuardedMotion(Motion):
    def __init__(self, nominal, settings, cutoff):
        self.settings = settings
        self.cutoff = cutoff
        self.max_age_ticks = round(settings['max_profile_age_s']/prior.PERIOD)
        self.guard_reason = 'no_profile'
        super().__init__(nominal,prior.PERIOD)

    def bind(self, identity):
        if self.identity!=identity:
            self.guard_reason = 'no_profile'
        super().bind(identity)

    def reject_tilt(self):
        if self.accepted is not None:
            self.guard_reason = 'new_tilt_window_required'
            self._parameters()

    def accept_profile(self, value, region, stamp):
        self.guard_reason = evidence(region,self.cutoff,self.settings['max_profile_span_m2'])
        self.receive(value,stamp)

    def for_tick(self, tick):
        if (self.guard_reason=='profile_used' and self.accepted is not None
                and tick-self.accepted.tick>self.max_age_ticks):
            self.guard_reason = 'profile_expired'
            self._parameters()

    def _parameters(self):
        cf,cr,rho = self.original
        value = self.accepted
        fit = (value.cf_m,value.cr_m,value.rho) if value else self.original
        a,b,c = fit
        guarded = c if self.guard_reason=='profile_used' else rho
        self.cf,self.cr,self.rho = np.array([(cf,cr,rho),(a,b,rho),(a,b,guarded),fit]).T
