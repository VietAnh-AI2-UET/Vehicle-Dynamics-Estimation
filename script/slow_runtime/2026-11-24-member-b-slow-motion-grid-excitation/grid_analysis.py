"""Re-run the immutable causal windows and widen only the diagnostic scan."""

from dataclasses import replace
from unittest.mock import patch

import numpy as np

from capture_grid import prior
from fit_region import fit
from guarded_motion import evidence
from profile_region import excess_loss, grid, node, scanned_region, valid_nodes
from run_profile import causal
from score_regime import decisions


def profile_stats(entry, calibration, experiment, nominal, guard):
    region = scanned_region(entry, calibration, experiment, nominal)
    nodes = entry['nodes']
    usable = valid_nodes(nodes)
    info = dict(reason=region['reason'], node_statuses={})
    for point in nodes:
        reason = point['reason']
        info['node_statuses'][reason] = info['node_statuses'].get(reason, 0)+1
    if not usable:
        return info
    losses = excess_loss(nodes, usable)
    best = nodes[min(losses, key=losses.get)]
    selected = [nodes[index]['rho_m2'] for index, loss in losses.items() if loss <= calibration['loss_cutoff']]
    info.update(best_rho_m2=best['rho_m2'], best_loss=best['loss'], unpadded=selected,
                conditional_min_singular=min(best['singular']), conditional_rel_scale_pct=(
                100*np.asarray(best['scales'])/best['theta']).tolist())
    if region['reason'] == 'region':
        state = evidence(region, calibration['loss_cutoff'], guard['max_profile_span_m2']) if region['narrow'] else 'wide_region'
        info.update(guard=state, padded=region['rho_range_m2'],
                    max_ratio_error_pct=(100*np.asarray(region['max_relative_error'])).tolist(),
                    ratio_point=region['value'], ratio_components=region['components'])
    return info


def edge_cause(info, low, high):
    if info.get('guard') != 'grid_edge':
        return None
    bounds = {'lower': low, 'upper': high}
    causes = {}
    for name, point, padded in zip(bounds, bounds.values(), info['padded'], strict=True):
        if abs(point-padded) <= 1e-12:
            if abs(info['best_rho_m2']-point) <= 1e-12:
                causes[name] = 'best_at_edge'
            elif any(abs(rho-point) <= 1e-12 for rho in info['unpadded']):
                causes[name] = 'best_interior_edge_compatible'
            else:
                causes[name] = 'padding_only'
    assert causes
    return causes


def outside(rho, low, high):
    return rho < low-1e-12 or rho > high+1e-12


def expanded_nodes(entry, window, nominal, dt, measurement, settings):
    previous = {round(n['rho_m2'], 9): n for n in entry['nodes']}
    result = []
    for rho in grid(settings, nominal.inertia_kgm2/nominal.mass_kg):
        key = round(rho, 9)
        if key in previous:
            result.append(previous[key])
        else:
            other = replace(nominal, inertia_kgm2=rho*nominal.mass_kg)
            result.append(node(fit(window, other, dt, measurement), rho, measurement))
    assert {round(n['rho_m2'], 9) for n in result}.issuperset(previous)
    return result


def audit_nominal(entry, window, nominal, dt, settings):
    candidate = fit(window, nominal, dt, settings)
    rho = nominal.inertia_kgm2/nominal.mass_kg
    observed = node(candidate, rho, settings)
    assert observed['reason'] == entry['reason']
    if entry['nodes']:
        archived = next(p for p in entry['nodes'] if p['rho_m2'] == rho)
        for field, value in observed.items():
            if field != 'reason':
                np.testing.assert_allclose(value, archived[field], rtol=1e-10, atol=1e-12)


def run(source, authorization, output, experiment, calibration, guard, requested):
    output.mkdir(parents=True)
    with prior.estimation_guard():
        seal = prior.read_json(source/'capture-seal.json')
        prior.write_json(output/'capture-seal.json', seal)
        _, entries = causal.load_fit(source)
        review = decisions(authorization)
        settings = dict(experiment['profile'], **requested)
        low, high = (experiment['profile'][key] for key in ('rho_min_m2', 'rho_max_m2'))
        assert settings['rho_min_m2'] < low <= high < settings['rho_max_m2']
        items = iter(entries)
        diagnostic = []

        def observer(window, nominal, dt, measurement):
            entry = next(items)
            audit_nominal(entry, window, nominal, dt, measurement)
            record = {k: entry[k] for k in ('tick', 'support', 'packet_sha256')}
            old = profile_stats(entry, calibration, experiment, nominal, guard)
            old['steer_std_rad'] = float(np.std(np.asarray(window)[:, 0]))
            record['narrow'] = old
            recorded = review.get(entry['tick'])
            candidate = old.get('guard')
            if candidate is not None and candidate != 'wide_region':
                assert recorded and candidate == recorded['offered_kind']
            else:
                assert recorded is None
            causes = edge_cause(old, low, high)
            if causes:
                wide = dict(entry, nodes=expanded_nodes(entry, window, nominal, dt, measurement, settings))
                new = profile_stats(wide, calibration, experiment, nominal, guard)
                gain = old['best_loss']-new['best_loss']
                assert gain >= -1e-10
                record.update(edge=causes, wide=new, gain=gain, beyond_cutoff=bool(gain > calibration['loss_cutoff']),
                              expanded_best_outside=outside(new['best_rho_m2'], low, high),
                              compatible_outside_nodes=sum(outside(rho, low, high) for rho in new['unpadded']))
            diagnostic.append(record)
            return dict(reason=entry['reason'])

        exact = {k: experiment[k] for k in ('fit', 'tilt_sensor', 'static_bias')}
        with patch.object(causal, 'fit', observer):
            causal.replay(output, exact)
        meta, reconstructed = causal.load_fit(output)
        assert next(items, None) is None and len(reconstructed) == len(diagnostic) == len(entries)
        for a, b in zip(reconstructed, entries, strict=True):
            assert all(a[k] == b[k] for k in ('tick', 'support', 'packet_sha256'))
        assert {d['tick'] for d in diagnostic if 'edge' in d} == {
            tick for tick, record in review.items() if record['offered_kind'] == 'grid_edge'}
        results = output/'same-source-profiles.json'
        prior.write_json(results, dict(windows=diagnostic, stages=meta['stages'], narrow_grid_m2=[low, high],
                                       wide_grid_m2=[settings['rho_min_m2'], settings['rho_max_m2']],
                                       loss_cutoff=calibration['loss_cutoff'], unauthorized=True))
    files = (results, output/'blind-summary.json', output/'blind-fits.jsonl.gz', output/'capture-seal.json',
             authorization/'validation.jsonl', source/'blind-fits.jsonl.gz')
    return {'hashes': {str(p): prior.link.sha(p) for p in files}, 'attempts': len(entries)}
