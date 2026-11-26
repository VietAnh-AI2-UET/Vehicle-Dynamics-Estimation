"""Permit bounded early looks before the fixed post-confirmation check."""

from collections import Counter, defaultdict

import numpy as np

from replay_motion import tick
from transition import TransitionHold, eligible, held_by_upstream, window_statistics


def joint(metrics, limits):
    return max(metrics[k]/bound for k,bound in limits.items())


class Budget:
    def __init__(self, lengths):
        self.lengths = lengths
        self.remaining = len(lengths)

    def probe(self, draft, frames, stamp, nominal, fit):
        first = len(self.lengths)-self.remaining
        for i in range(len(self.lengths)-1,first-1,-1):
            length = self.lengths[i]
            check = window_statistics(draft,frames,stamp,length,nominal,fit)
            if check is not None:
                self.remaining = len(self.lengths)-i-1
                return length, check
        return None


def learn(development, settings, fixed, fit, maximum_s):
    block_data = defaultdict(list)
    counts = Counter()
    windows = settings['short_windows_s']
    limits = fixed['limits']
    duration = fixed['duration_s']
    for seed, nominal, frames, drafts, events, load in development:
        for draft in drafts.values():
            if draft.confirmation['proposed_oldest_tick'] < load:
                continue
            looks = []
            budget = Budget(windows)
            for stamp in range(draft.stamp+1,min(len(frames), draft.stamp+tick(maximum_s)+1)):
                row = frames[stamp]
                if not eligible(row,draft.value.identity) or held_by_upstream(events.get(stamp)):
                    if looks:
                        counts['interrupted_drafts'] += 1
                    break
                if stamp-draft.stamp < tick(duration):
                    if row['gate'] and budget.remaining:
                        looked = budget.probe(draft,frames,stamp,nominal,fit)
                        if looked is not None:
                            length, check = looked
                            looks.append(dict(tick=stamp,duration_s=length,joint=joint(check['metrics'],limits)))
                    continue
                if not looks:
                    break
                full = window_statistics(draft,frames,stamp,duration,nominal,fit)
                if full is not None:
                    long = joint(full['metrics'],limits)
                    gaps = [max(0.,long-look['joint']) for look in looks]
                    block = (draft.stamp-load)//tick(settings['development_block_s'])
                    sample = dict(provisional_tick=draft.stamp, full_tick=stamp, full_joint=long,
                                  early=looks, max_growth=max(gaps))
                    block_data[seed,block].append(sample)
                    break
            counts['gate_eligible_short_looks']+=len(looks)
    blocks = [dict(seed=seed,block=block, draft_count=len(runs), max_growth=max(x['max_growth'] for x in runs),
                   observations=runs) for (seed,block),runs in sorted(block_data.items())]
    coverage = Counter(group['seed'] for group in blocks)
    ready = all(coverage[r[0]]>=settings['min_blocks_per_seed'] for r in development)
    quantile = (float(np.quantile([r['max_growth'] for r in blocks],settings['development_quantile'],method='higher'))
                if ready else None)
    value = max(settings['margin_floor'],quantile) if quantile is not None else None
    if value is not None and value >= 1.:
        value = None
    return dict(margin=value, higher_quantile=quantile, blocks=blocks, per_seed=dict(coverage), counts=dict(counts))


class SequentialHold(TransitionHold):
    def __init__(self, settings, fixed, pending_seconds, short, calibration):
        super().__init__(settings,fixed,pending_seconds)
        self.lengths = tuple(short['short_windows_s'])
        self.margin = calibration['margin']
        self.short_stamp = None
        self.budget = Budget(self.lengths)

    def step(self, frames, now, incoming, decision, mc, nominal, fit):
        notes, release = super().step(frames,now,incoming,decision,mc,nominal,fit)
        candidate = self.pending
        if candidate is None or self.margin is None or release is not None:
            return notes,release
        if now-candidate.stamp >= tick(self.rule['duration_s']):
            return notes,None
        if candidate.stamp != self.short_stamp:
            self.short_stamp = candidate.stamp
            self.budget = Budget(self.lengths)
        valid_gate = (frames[now]['gate'] and mc['state_qualified']=='True' and bool(mc.get('valid_until_t')) and
                      float(frames[now]['t'])<=float(mc['valid_until_t']))
        if not self.budget.remaining or not valid_gate:
            return notes,None
        found = self.budget.probe(candidate,frames,now,nominal,fit)
        if found is None:
            return notes,None
        length, check = found
        level = joint(check['metrics'],self.rule['limits'])
        details = dict(duration_s=length, joint=level, margin=self.margin, total=level+self.margin,
                       remaining_lengths=self.budget.remaining)
        proof = dict(check,sequential=details)
        note = dict(tick=now,provisional_tick=candidate.stamp,proposed_tick=candidate.value.tick,probe=proof)
        if details['total'] > 1.:
            notes.append(dict(note,reason='short_inconclusive'))
            return notes,None
        self.pending = None
        notes.append(dict(note,reason='released',release_packet_sha256=mc['packet_sha256']))
        return notes,(candidate,proof)
