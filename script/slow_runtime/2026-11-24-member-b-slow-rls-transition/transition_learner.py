"""Stage a raw RLS candidate, confirm across a transition, and restart only on agreed evidence."""

from dataclasses import dataclass

import numpy as np

from raw_model import Learner, Window, bounded, compatible, recursive


@dataclass(frozen=True)
class Pending:
    first: Window
    second: Window
    theta: np.ndarray
    covariance: np.ndarray
    restarted: bool

    @property
    def stamp(self):
        return self.second.end


def directed_shift(a, b, held, minimum_fraction):
    first,second = a[:2]/held[:2]-1., b[:2]/held[:2]-1.
    return bool(np.any((first>=minimum_fraction)&(second>=minimum_fraction)) or
                np.any((first<=-minimum_fraction)&(second<=-minimum_fraction)))


class TransitionLearner(Learner):
    def __init__(self, *args, restart, witness, witness_duration, maximum_wait, recheck, shift, note_event):
        super().__init__(*args)
        self.restart = restart
        self.witness = witness
        self.witness_duration = witness_duration
        self.maximum_wait = maximum_wait
        self.recheck = recheck
        self.shift = shift
        self.note_event = note_event
        self.fence = -1
        self.pending = None
        self.last_probe = None
        self.publication = None

    def record(self, reason, proposal=None):
        self.reasons[reason] += 1
        return reason,proposal

    def commit(self, stamp, candidate, probe):
        assert max(self.last_end,self.fence)<candidate.first.oldest<=candidate.first.first<=candidate.first.end
        assert candidate.first.end<candidate.second.oldest<=candidate.second.first<=candidate.stamp<=stamp
        if probe is not None:
            assert candidate.stamp<probe['oldest_tick']<=probe['start_tick']<=probe['stop_tick']==stamp
        else:
            assert candidate.stamp==stamp
        self.theta,self.covariance = candidate.theta,candidate.covariance
        self.last_end = stamp
        self.version += 1
        self.pending = None
        self.candidates.clear()
        self.publication = dict(stage_tick=candidate.stamp, restart=candidate.restarted, witness=probe)
        self.note_event(dict(tick=stamp,reason='published',**self.publication))
        return self.record('updated',(candidate.first,candidate.second))

    def confirm(self, stamp, gate):
        candidate = self.pending
        if stamp-candidate.stamp>self.maximum_wait:
            self.pending = None
            self.note_event(dict(tick=stamp,reason='pending_expired',stage_tick=candidate.stamp))
            return self.record('pending_expired')
        if stamp-candidate.stamp<self.witness_duration:
            return self.record('pending_witness')
        if not gate and self.last_probe is not None and stamp-self.last_probe<self.recheck:
            return self.record('pending_witness')
        self.last_probe = stamp
        proof = self.witness(candidate,stamp,self.identity)
        if proof is None:
            return self.record('pending_witness')
        if proof['failed_metrics']:
            self.pending = None
            self.candidates.clear()
            self.fence = stamp
            self.note_event(dict(tick=stamp,reason='transition_veto',stage_tick=candidate.stamp,proof=proof))
            return self.record('transition_veto')
        if not gate:
            return self.record('witness_waits_M5')
        return self.commit(stamp,candidate,proof)

    def step(self, stamp, identity, gate, window, scheduled, source_valid):
        if identity!=self.identity:
            self.identity = identity
            self.candidates.clear()
            self.last_end = self.fence = -1
            self.theta,self.covariance = self.initial,self.initial_covariance
            self.pending = None
        self.publication = None
        if not source_valid:
            window = None
            self.candidates.clear()
            if self.pending is not None:
                self.note_event(dict(tick=stamp,reason='source_break',stage_tick=self.pending.stamp))
                self.pending = None
        if self.pending is not None:
            return self.confirm(stamp,gate)
        if window is not None and window.oldest<=max(self.fence,self.last_end):
            window = None
        while self.candidates and stamp-self.candidates[0].end>self.window_ticks+self.max_gap_ticks:
            self.candidates.popleft()
        proof = None
        if window is not None:
            proof = next((p for p in reversed(self.candidates) if p.end<window.oldest),None)
            if scheduled:
                self.candidates.append(window)
        if not gate:
            return self.record('M5_closed')
        if window is None:
            return self.record('qualification_or_window')
        if proof is None:
            return self.record('no_disjoint_window')
        a,b = proof.independent,window.independent
        if not compatible(a,b,self.rules):
            return self.record('disjoint_fit_disagreement')
        phi,y = np.concatenate((proof.phi,window.phi)),np.concatenate((proof.response,window.response))

        def update(prior):
            value,cov = recursive(self.theta,prior,phi,y,self.forgetting,self.rules['axle_force_speed_noise'])
            good = bounded(value,self.rules) and compatible(value,a,self.rules) and compatible(value,b,self.rules)
            return (value,cov) if good else None

        restarted = False
        try:
            result = update(self.covariance)
            if result is None and self.restart and directed_shift(a,b,self.theta,self.shift):
                result = update(self.initial_covariance)
                restarted = result is not None
        except np.linalg.LinAlgError:
            return self.record('invalid_covariance')
        if result is None:
            return self.record('recursive_fit_disagreement')
        draft = Pending(proof,window,*result,restarted)
        if self.witness is None:
            return self.commit(stamp,draft,None)
        self.pending = draft
        self.last_probe = None
        self.note_event(dict(tick=stamp,reason='staged',restart=restarted,oldest=proof.oldest,
                             theta=draft.theta.tolist(),version=self.version))
        return self.record('staged')
