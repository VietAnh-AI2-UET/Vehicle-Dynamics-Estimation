"""Treat a short confirmation window as sufficient only when both ratios are resolved."""

from collections import defaultdict
from dataclasses import replace

import numpy as np

from capture_early import prior
from confirm import ELIGIBLE
from fit_region import response
from regime import ChangeConfirmation, regions_overlap
from replay_motion import tick
from short_window import tail
from validation import disjoint, offered_kind, predict


def independent_tail(old, new, frames, durations):
    for duration in durations:
        window = tail(new, frames, duration)
        if window is not None and disjoint(old, window):
            return duration, window
    return None, None


def local_information(proposal, window, frames, nominal, fit, kind, step):
    assert disjoint(proposal, window)
    start = window['support']['window_start_tick']
    rows = frames[start:window['value'].tick+1]
    assert min(row['oldest'] for row in rows) == window['support']['earliest_dynamic_source_tick']
    values = np.array([(row['steer'], row['g'], *row['channels'], row['speed']) for row in rows])
    if not np.isfinite(values).all() or np.ptp(values[:, 4]) > fit['max_speed_span_mps']:
        return None
    speed = values[:, 4].mean()
    inputs = values[:, :2]
    observed = values[:, 2:4]
    weights = np.array([fit['yaw_sigma_radps'], fit['force_sigma_mps2']])
    p = proposal['value']
    ratios = np.array([p.cf_m, p.cr_m])
    model = replace(nominal, inertia_kgm2=p.rho*nominal.mass_kg) if kind == 'profile_used' else nominal

    def design(theta, vehicle):
        forced, nuisance = response(theta, vehicle, speed, prior.PERIOD, inputs)
        return (forced/weights).ravel(), (nuisance/weights[None, :, None]).reshape(-1, 4)

    forced, nuisance = design(ratios, model)
    target = (observed/weights).ravel()-forced
    initial, _, rank, _ = np.linalg.lstsq(nuisance, target, rcond=None)
    if rank != 4:
        return None

    def modeled(theta, vehicle):
        forcing, basis = design(theta, vehicle)
        return forcing+basis@initial

    variations = step*np.eye(2)
    derivative = np.column_stack([(modeled(ratios*(1+change), model)-modeled(ratios*(1-change), model))/(2*step)
                                  for change in variations])
    inertia_high = replace(model, inertia_kgm2=model.inertia_kgm2*(1+step))
    inertia_low = replace(model, inertia_kgm2=model.inertia_kgm2*(1-step))
    inertia_direction = (modeled(ratios, inertia_high)-modeled(ratios, inertia_low))/(2*step)
    basis = np.column_stack((nuisance, inertia_direction))
    combined = np.column_stack((derivative, target))
    coeff, _, rank, _ = np.linalg.lstsq(basis, combined, rcond=None)
    if rank != 5:
        return None
    projected = combined-basis@coeff
    jacobian, residual = projected[:, :2], projected[:, 2]
    u, singular, vh = np.linalg.svd(jacobian, full_matrices=False)
    if singular[-1] <= np.finfo(float).eps*len(rows)*singular[0]:
        return None
    shift = vh.T@((u.T@residual)/singular)
    unexplained = residual-jacobian@shift
    variance = max(1., float(unexplained@unexplained)/(len(residual)-7))
    scale = np.linalg.norm(vh.T/singular, axis=1)*np.sqrt(variance*max(1, tick(fit['cluster_s'])))
    result = dict(relative_shift=shift.tolist(), relative_scale=scale.tolist(),
                  smallest_singular=float(singular[-1]), condition=float(singular[0]/singular[-1]))
    return result if np.isfinite(np.r_[shift, scale, singular, result['condition']]).all() else None


def calibrated_multiplier(samples, settings, conf, guard, profile, fit):
    samples_by_block = defaultdict(list)
    for name, nominal, frames, event in samples:
        choices = [(r['offer'], offered_kind(r['offer'], guard, profile)) for r in frames
                   if 'offer' in r and r['offer']['support']['earliest_dynamic_source_tick'] >= event]
        for index, (new, kind) in enumerate(choices):
            if kind not in ELIGIBLE:
                continue
            later = tail(new, frames, 2.0)
            if later is None:
                continue
            end = new['value'].tick
            for old, old_kind in choices[:index]:
                elapsed = end-old['value'].tick
                if (old_kind not in ELIGIBLE or elapsed > tick(conf['pending_expiry_s']) or
                        disjoint(old, later) or not regions_overlap(old['region'], new['region'])):
                    continue
                duration, window = independent_tail(old, new, frames, settings['windows_s'])
                if window is None:
                    continue
                info = local_information(old, window, frames, nominal, fit, old_kind, settings['finite_difference'])
                if info is not None:
                    z = max(abs(np.asarray(info['relative_shift']))/info['relative_scale'])
                    samples_by_block[(name, (end-event)//tick(settings['cluster_s']))].append((float(z), duration))
    blocks = [dict(source=key[0], block=key[1], samples=len(data), max_shift_scale=max(z for z, _ in data))
              for key, data in sorted(samples_by_block.items())]
    assert len(blocks) >= settings['min_clusters'] and {b['source'] for b in blocks} == {s[0] for s in samples}
    q = float(np.quantile([b['max_shift_scale'] for b in blocks], settings['development_quantile'], method='higher'))
    return dict(multiplier=max(q, settings['min_multiplier']), quantile_value=q,
                pairs=sum(b['samples'] for b in blocks), blocks=blocks)


class EarlyConfirmation(ChangeConfirmation):
    def __init__(self, conf, limits, duration, change, settings, multiplier):
        super().__init__(conf, limits, duration, change)
        self.early_settings = settings
        self.multiplier = multiplier

    def check(self, offer, kind, frames, nominal, fit):
        report, accepted = super().check(offer, kind, frames, nominal, fit)
        if report['reason'] != 'awaiting_disjoint_source':
            return report, accepted

        previous, previous_kind = self.pending, self.kind
        duration, window = independent_tail(previous, offer, frames, self.early_settings['windows_s'])
        if window is None:
            report['early'] = dict(reason='no_independent_short_window')
            return report, None
        early = dict(duration_s=duration, proposed_tick=previous['value'].tick,
                     validation_oldest_tick=window['support']['earliest_dynamic_source_tick'])
        report['early'] = early
        if not regions_overlap(previous['region'], offer['region']):
            early['reason'] = 'separated_regions_wait_for_veto'
            return report, None

        quality = predict(previous, window, frames, nominal, dict(fit, window_s=duration), previous_kind)
        early['prediction'] = quality
        stats = local_information(previous, window, frames, nominal, fit, previous_kind,
                                  self.early_settings['finite_difference'])
        early['information'] = stats
        if stats is not None:
            extent = (abs(np.asarray(stats['relative_shift']))+self.multiplier*np.asarray(stats['relative_scale']))
            early['relative_extents'] = extent.tolist()
        if quality is None or any(quality[k] > bound for k, bound in self.limits.items()):
            early['reason'] = 'short_prediction_failed'
            return report, None
        if (stats is None or stats['smallest_singular'] < fit['min_scaled_singular'] or
                stats['condition'] > fit['max_scaled_condition']):
            early['reason'] = 'weak_two_ratio_information'
            return report, None
        if max(extent) > self.early_settings['max_relative_width']:
            early['reason'] = 'two_ratio_region_too_wide_or_shifted'
            return report, None

        early['reason'] = 'published'
        stamp = offer['value'].tick
        self.pending, self.kind = offer, kind
        self.count += 1
        value = replace(previous['value'], tick=stamp, version=self.count)
        return dict(reason='confirmed', evaluation_mode='early', early=early, proposed_tick=previous['value'].tick,
                    proposed_oldest_tick=previous['support']['earliest_dynamic_source_tick'], validated_tick=stamp,
                    validation_oldest_tick=early['validation_oldest_tick'], validation_frames=tick(duration)+1,
                    validation_start_tick=window['support']['window_start_tick'], statistics=quality, failed_metrics=[],
                    published_version=value.version), (value, previous['region'])
