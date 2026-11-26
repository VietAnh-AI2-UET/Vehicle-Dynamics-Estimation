"""Hold a provisional confirmation until wholly later observations arrive."""

from collections import Counter, defaultdict
from dataclasses import dataclass, replace
import math

import numpy as np

from capture_hold import prior
from confirm import ELIGIBLE
from fit_region import response
from replay_motion import tick


RMSE = ('yaw_rmse', 'force_rmse')
DRIFT = ('yaw_drift', 'force_drift')
CANCEL = ('pending_cancelled_model_change', 'source_before_change_fence')


@dataclass(frozen=True)
class Draft:
    value: object
    region: dict
    kind: str
    confirmation: dict

    @property
    def stamp(self):
        return self.confirmation['validated_tick']


def eligible(row, identity):
    return 'channels' in row and row['tilt_status'] == 'qualified_tilt' and row['identity'] == identity


def held_by_upstream(record):
    return bool(record and (record['offered_kind'] not in ELIGIBLE or record['reason'] in CANCEL))


def window_statistics(draft, frames, stop, duration, nominal, fit):
    old_start = draft.confirmation['validation_start_tick']
    count = tick(duration)+1
    new_start = stop-count+1
    if new_start <= draft.stamp or draft.stamp-old_start+1 < count:
        return None
    rows = frames[old_start:stop+1]
    if len(rows) != stop-old_start+1 or any(not eligible(row, draft.value.identity) for row in rows):
        return None
    oldest = min(row['oldest'] for row in rows[-count:])
    if oldest <= draft.stamp:
        return None
    speed = np.array([r['speed'] for r in rows])
    if np.ptp(speed) > fit['max_speed_span_mps']:
        return None
    u = np.array([[r['steer'], r['g']] for r in rows])
    y = np.array([r['channels'] for r in rows])
    scales = np.array([fit['yaw_sigma_radps'], fit['force_sigma_mps2']])
    value = draft.value
    vehicle = replace(nominal, inertia_kgm2=value.rho*nominal.mass_kg) if draft.kind == 'profile_used' else nominal
    old_count = draft.stamp-old_start+1
    forced, nuisance = response((value.cf_m, value.cr_m), vehicle, float(speed[:old_count].mean()), prior.PERIOD, u)
    basis = (nuisance[:, :, :2]/scales[None, :, None]).reshape(-1, 2)
    residual = ((y-forced)/scales).ravel()
    coef, _, rank, _ = np.linalg.lstsq(basis[:2*old_count], residual[:2*old_count], rcond=None)
    if rank != 2:
        return None
    physical = (residual-basis@coef).reshape(-1, 2)*scales
    reference = physical[old_count-count:old_count]
    probe = physical[-count:]
    rms = np.sqrt(np.mean(probe**2, axis=0))
    drift = probe.mean(axis=0)-reference.mean(axis=0)
    if not np.isfinite(np.r_[rms, drift]).all():
        return None
    metrics = dict(zip((*RMSE, *DRIFT), (*map(float, rms), *map(float, abs(drift))), strict=True))
    return dict(start_tick=new_start, oldest_tick=oldest, stop_tick=stop, frames=count,
                reference_start_tick=draft.stamp-count+1, signed_mean_shift=drift.tolist(), metrics=metrics)


def calibrate(development, settings, inherited, fit):
    blocks = defaultdict(list)
    limit = tick(settings['max_wall_s'])
    recheck = tick(settings['check_every_s'])
    for name, nominal, frames, drafts, decisions, event in development:
        for draft in drafts.values():
            if draft.confirmation['proposed_oldest_tick'] < event:
                continue
            for duration in settings['candidate_windows_s']:
                next_probe = draft.stamp+tick(duration)
                for end in range(draft.stamp+1, min(len(frames), draft.stamp+limit+1)):
                    row = frames[end]
                    if not eligible(row, draft.value.identity) or held_by_upstream(decisions.get(end)):
                        break
                    if end < next_probe and not row['gate']:
                        continue
                    proof = window_statistics(draft, frames, end, duration, nominal, fit)
                    if proof is not None:
                        block = (end-event)//tick(settings['development_block_s'])
                        blocks[duration,name,block].append(proof['metrics'])
                        next_probe = end+recheck
                        if row['gate']:
                            break
    table = []
    chosen = None
    for duration in settings['candidate_windows_s']:
        maxima = [dict(seed=name, block=block, samples=len(values),
                       maxima={k:max(p[k] for p in values) for k in (*RMSE,*DRIFT)})
                  for (window,name,block),values in sorted(blocks.items()) if duration == window]
        counts = Counter(track['seed'] for track in maxima)
        enough = all(counts[s[0]] >= settings['min_blocks_per_seed'] for s in development)
        quantile = {k:float(np.quantile([p['maxima'][k] for p in maxima], settings['development_quantile'],
                        method='higher')) for k in (*RMSE,*DRIFT)} if maxima else {}
        bounds = dict(quantile)
        if bounds:
            bounds.update({k:max(bounds[k], floor) for k,floor in settings['mean_drift_floor'].items()})
        qualified = enough and all(bounds[k] <= inherited[metric]
            for k,metric in zip((*RMSE,*DRIFT),(*RMSE,*RMSE),strict=True))
        table.append(dict(duration_s=duration, blocks=maxima, qualified=qualified, quantiles=quantile, tested_bounds=bounds))
        if qualified and chosen is None:
            chosen = dict(duration_s=duration, limits={k:inherited[k] for k in RMSE} | {k:bounds[k] for k in DRIFT})
    return dict(selected=chosen, tested=table)


class TransitionHold:
    def __init__(self, settings, calibration, pending_seconds):
        self.pending = None
        self.last_probe = None
        self.maximum_age = tick(settings['max_wall_s'])
        self.proposal_age = tick(pending_seconds)
        self.spacing = tick(settings['check_every_s'])
        self.rule = calibration['selected']

    def step(self, frames, now, incoming, decision, mc, nominal, fit):
        row = frames[now]
        notes = []
        pending = self.pending

        def note(reason, proposal, **data):
            notes.append(dict(tick=now, reason=reason, provisional_tick=proposal.stamp,
                              proposed_tick=proposal.value.tick, **data))

        if pending is not None:
            reason = None
            if not eligible(row, pending.value.identity):
                reason = 'source_or_identity_break'
            elif held_by_upstream(decision):
                reason = 'upstream_veto'
            elif now-pending.stamp > self.maximum_age or now-pending.value.tick > self.proposal_age:
                reason = 'expired'
            if reason is not None:
                note(reason, pending)
                self.pending = None
        if incoming is not None:
            if self.rule is None:
                note('no_development_rule', incoming)
            elif self.pending is None:
                assert incoming.stamp == now and eligible(row, incoming.value.identity) and row['gate']
                self.pending = incoming
                self.last_probe = None
                note('staged', incoming)
            else:
                note('busy', incoming)
        pending = self.pending
        if pending is None or now-pending.stamp < tick(self.rule['duration_s']):
            return notes, None
        permit = (row['gate'] and mc['state_qualified'] == 'True' and bool(mc.get('valid_until_t')) and
                  float(row['t']) <= float(mc['valid_until_t']))
        if self.last_probe is not None and now-self.last_probe < self.spacing and not permit:
            return notes, None
        proof = window_statistics(pending, frames, now, self.rule['duration_s'], nominal, fit)
        if proof is None:
            return notes, None
        self.last_probe = now
        failed = [k for k,bound in self.rule['limits'].items() if proof['metrics'][k] > bound]
        if failed:
            note('transition_rejected', pending, failed_metrics=failed, probe=proof, gate=permit)
            self.pending = None
        elif permit:
            note('released', pending, probe=proof, release_packet_sha256=mc['packet_sha256'])
            self.pending = None
            return notes, (pending, proof)
        else:
            note('waiting_gate', pending, probe=proof)
        return notes, None
