"""Causal negative evidence for a pending proposal in the isolated replay."""

from collections import defaultdict
from dataclasses import replace
import math

import numpy as np

from capture_regime import prior
from confirm import ELIGIBLE
from fit_region import response
from replay_motion import tick
from short_window import ShortConfirmation, tail
from validation import disjoint, offered_kind, predict


def regions_overlap(old,new):
    return any(all(hi>=right_lo and right_hi>=lo
                   for lo,hi,right_lo,right_hi in zip(a['lower'],a['upper'],b['lower'],b['upper'],strict=True))
               for a in old['components'] for b in new['components'])


def model_error(record, mode, nominal, speed, inputs, measured, scales):
    v=record['value']
    vehicle=(replace(nominal,inertia_kgm2=v.rho*nominal.mass_kg) if mode=='profile_used' else nominal)
    y,nuisance=response((v.cf_m,v.cr_m),vehicle,speed,prior.PERIOD,inputs)
    initial=(nuisance[:,:,:2]/scales[None,:,None]).reshape(-1,2)
    target=((measured-y)/scales).ravel()
    coefficients,_,rank,_=np.linalg.lstsq(initial,target,rcond=None)
    if rank!=2:
        return None
    mse=float(np.mean((target-initial@coefficients)**2))
    return mse if math.isfinite(mse) else None


def gain(old,new,old_kind,new_kind,window,frames,nominal,fit):
    assert disjoint(old,window)
    s=window['support']
    rows=frames[s['window_start_tick']:window['value'].tick+1]
    if not rows or any('channels' not in r or r['identity']!=old['value'].identity for r in rows):
        return None
    assert min(r['oldest'] for r in rows)==s['earliest_dynamic_source_tick']
    speed=np.array([r['speed'] for r in rows])
    if np.ptp(speed)>fit['max_speed_span_mps']:
        return None
    inputs=np.array([[r['steer'],r['g']] for r in rows])
    measured=np.array([r['channels'] for r in rows])
    scale=np.array([fit['yaw_sigma_radps'],fit['force_sigma_mps2']])
    a,b=[model_error(p,kind,nominal,float(speed.mean()),inputs,measured,scale)
         for p,kind in ((old,old_kind),(new,new_kind))]
    return dict(old_mse=a,new_mse=b,gain=a-b) if a is not None and b is not None else None


def train(data, settings, validation, guard, calibration, experiment, duration):
    groups=defaultdict(list)
    for name,nominal,frames,event in data:
        offers=[r['offer'] for r in frames if 'offer' in r and
                r['offer']['support']['earliest_dynamic_source_tick']>=event]
        choices=[(r,offered_kind(r,guard,calibration)) for r in offers]
        for i,(new,kind) in enumerate(choices):
            if kind not in ELIGIBLE:
                continue
            window=tail(new,frames,duration)
            if window is None:
                continue
            end=new['value'].tick
            for old,old_kind in choices[:i]:
                if (old_kind not in ELIGIBLE or end-old['value'].tick>tick(validation['pending_expiry_s'])
                        or not disjoint(old,window)):
                    continue
                r=gain(old,new,old_kind,kind,window,frames,nominal,experiment['fit'])
                if r:
                    groups[(name,(end-event)//tick(settings['cluster_s']))].append(max(0.,r['gain']))
    blocks=[dict(source=k[0],interval=k[1],count=len(g),highest_gain=max(g)) for k,g in sorted(groups.items())]
    assert len(blocks)>=settings['min_groups'] and {b['source'] for b in blocks}=={item[0] for item in data}
    cutoff=float(np.quantile([b['highest_gain'] for b in blocks],settings['training_quantile'],method='higher'))
    return dict(cutoff=max(cutoff,settings['floor']),tests=sum(b['count'] for b in blocks),blocks=blocks)


class ChangeConfirmation(ShortConfirmation):
    def __init__(self, settings, limits, duration, change):
        super().__init__(settings,limits,duration)
        self.change=change
        self.fence=None
        self.fence_identity=None

    def check(self,offer,kind,frames,nominal,fit):
        identity=offer['value'].identity
        if self.fence_identity!=identity:
            self.fence=None
            self.fence_identity=identity
        if kind not in ELIGIBLE:
            return super().check(offer,kind,frames,nominal,fit)
        if self.fence is not None and offer['support']['earliest_dynamic_source_tick']<=self.fence:
            self.clear()
            return dict(reason='source_before_change_fence',fence_tick=self.fence),None
        pending=self.pending
        examined=None
        if pending is not None:
            window=tail(offer,frames,self.duration)
            if window is not None and disjoint(pending,window):
                overlap=regions_overlap(pending['region'],offer['region'])
                stats=None if overlap else gain(pending,offer,self.kind,kind,window,frames,nominal,fit)
                examined=dict(regions_overlap=overlap,comparison=stats)
                if stats is not None and stats['gain']>self.change:
                    unguarded=predict(pending,window,frames,nominal,dict(fit,window_s=self.duration),self.kind)
                    old_pass=bool(unguarded and all(unguarded[k]<=v for k,v in self.limits.items()))
                    self.fence=window['support']['earliest_dynamic_source_tick']
                    report=dict(reason='pending_cancelled_model_change',proposed_tick=pending['value'].tick,
                        proposed_oldest_tick=pending['support']['earliest_dynamic_source_tick'],
                        compared_tick=offer['value'].tick,compared_oldest_tick=offer['support']['earliest_dynamic_source_tick'],
                        validation_oldest_tick=self.fence,**stats,veto_threshold=self.change,
                        would_pass_two_second_confirmation=old_pass)
                    self.clear()
                    return report,None
        report,value=super().check(offer,kind,frames,nominal,fit)
        if examined is not None:
            report['regime_check']=examined
        return report,value
