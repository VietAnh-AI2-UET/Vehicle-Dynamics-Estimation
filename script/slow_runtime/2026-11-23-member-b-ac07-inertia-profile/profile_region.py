"""Fit conditional stiffness regions across a prespecified inertia-per-mass grid."""

from collections import Counter, defaultdict
from dataclasses import replace

import numpy as np

from fit_region import box, fit, understeer


INPUT_BLOCKS = {'nonfinite_measurement', 'speed_range', 'insufficient_steering_excitation'}
UNRESOLVED = {'numeric_failure', 'optimizer_failed', 'invalid_local_scale'}


def grid(settings, nominal_rho):
    low, high, step = (settings[k] for k in ('rho_min_m2', 'rho_max_m2', 'rho_step_m2'))
    n = round((high - low) / step)
    assert n > 0 and abs(low + step * n - high) < 1e-9 and low <= nominal_rho <= high
    return sorted(set(np.linspace(low, high, n + 1)) | {nominal_rho})


def node(result, rho, measurement):
    data = {k: result[k] for k in ('reason', 'theta', 'scales', 'singular') if k in result}
    if 'yaw_rmse_radps' in result:
        yaw = result['yaw_rmse_radps'] / measurement['yaw_sigma_radps']
        force = result['force_rmse_mps2'] / measurement['force_sigma_mps2']
        data.update(loss=yaw*yaw+force*force, yaw_rmse_radps=result['yaw_rmse_radps'],
                    force_rmse_mps2=result['force_rmse_mps2'])
    return dict(data, rho_m2=rho)


def scan(window, nominal, dt, measurement, settings):
    base = fit(window, nominal, dt, measurement)
    if base['reason'] in INPUT_BLOCKS:
        return dict(base, scan_status=base['reason'], nodes=[])
    rho0 = nominal.inertia_kgm2 / nominal.mass_kg
    nodes = []
    for rho in grid(settings, rho0):
        result = base if rho == rho0 else fit(window, replace(nominal, inertia_kgm2=rho*nominal.mass_kg),
                                             dt, measurement)
        nodes.append(node(result, rho, measurement))
    return dict(base, scan_status='evaluated', nodes=nodes)


def nearest_node(nodes, rho):
    return min(range(len(nodes)), key=lambda i: (abs(nodes[i]['rho_m2'] - rho), i))


def valid_nodes(nodes):
    return [i for i, n in enumerate(nodes) if n['reason'] == 'fit']


def excess_loss(nodes, indices):
    best = min(nodes[i]['loss'] for i in indices)
    return {i: nodes[i]['loss'] - best for i in indices}


def calibrate(development, base_calibration, plan, tick):
    score, settings = plan['score'], plan['profile']
    buckets = defaultdict(list)
    missing = Counter()
    for meta, entries, original, _ in development:
        event = original['event']
        epoch_tick = tick(event['t'])
        target = np.asarray(event['after'][:2])
        rho = event['rho_plant_after']
        for entry in entries:
            if entry['support']['earliest_dynamic_source_tick'] < epoch_tick:
                continue
            nodes = entry['nodes']
            if not nodes or any(n['reason'] in UNRESOLVED for n in nodes):
                missing['incomplete_profile'] += 1
                continue
            index = nearest_node(nodes, rho)
            if nodes[index]['reason'] != 'fit':
                missing['reference_inertia_grid_node_ineligible'] += 1
                continue
            loss = excess_loss(nodes, valid_nodes(nodes))[index]
            scale = max(abs(np.asarray(nodes[index]['theta']) - target) / nodes[index]['scales'])
            block = (entry['tick'] - epoch_tick) // tick(plan['fit']['window_s'])
            buckets[(original['seed'], original['policy'], block)].append((float(loss), float(scale)))
    groups = [dict(seed=seed, policy=policy, block=block, n=len(vals), max_excess=max(x[0] for x in vals),
                   max_stiffness_scale=max(x[1] for x in vals))
              for (seed, policy, block), vals in sorted(buckets.items())]
    counts = Counter(group['policy'] for group in groups)
    required = score['min_development_case_clusters']
    if any(counts[policy] < required for policy in ('fixed_iz', 'fixed_iz_over_mass')):
        return dict(loss_cutoff=None, stiffness_multiplier=None, base=base_calibration, groups=groups,
                    excluded=dict(missing), reason='insufficient_development_policy_coverage')
    quantile = score['development_quantile']
    bound = lambda field: float(np.quantile([g[field] for g in groups], quantile, method='higher'))
    return dict(loss_cutoff=max(settings['loss_floor'], bound('max_excess')),
                stiffness_multiplier=max(1., bound('max_stiffness_scale')), base=base_calibration,
                groups=groups, groups_by_policy=dict(counts), excluded=dict(missing), quantile=quantile)


def envelope(components, tolerance, ku_tolerance, nominal, center=None):
    low = np.min([region['lower'] for region in components], axis=0)
    high = np.max([region['upper'] for region in components], axis=0)
    if min(low) <= 0.:
        return dict(reason='nonpositive_ratio_bound')
    # Harmonic midpoint minimizes maximum error against either candidate as denominator.
    point = np.asarray(center) if center is not None else 2*low*high/(low+high)
    errors = np.maximum(point / low - 1, 1 - point / high)
    ku_bounds = [min(region['ku_bounds'][0] for region in components),
                 max(region['ku_bounds'][1] for region in components)]
    ku = float(understeer(point, nominal))
    kus_error = max(ku / ku_bounds[0] - 1, 1 - ku / ku_bounds[1]) if min(ku_bounds) > 0 and ku > 0 else None
    return dict(reason='region', value=point.tolist(), bounds=[low.tolist(), high.tolist()],
                max_relative_error=errors.tolist(), narrow=bool(max(errors) <= tolerance),
                ku=ku, ku_bounds=ku_bounds, ku_max_relative_error=kus_error,
                ku_narrow=bool(kus_error is not None and kus_error <= ku_tolerance))


def nominal_region(entry, calibration, plan, nominal):
    multiplier = calibration['base']['multiplier']
    if entry['reason'] != 'fit':
        return dict(reason=entry['reason'])
    if multiplier is None:
        return dict(reason='no_nominal_calibration')
    score = plan['score']
    component = box(entry['theta'], entry['scales'], multiplier, score['ratio_tolerance'], nominal)
    merged = envelope([component], score['ratio_tolerance'], score['kus_tolerance_exploratory'],
                      nominal, center=entry['theta'])
    return dict(merged, components=[component])


def scanned_region(entry, calibration, plan, nominal):
    cutoff = calibration['loss_cutoff']
    if cutoff is None:
        return dict(reason='no_scan_calibration')
    nodes = entry['nodes']
    if not nodes:
        return dict(reason=entry['scan_status'])
    if any(n['reason'] in UNRESOLVED for n in nodes):
        return dict(reason='unresolved_scan_grid')
    available = valid_nodes(nodes)
    if not available:
        return dict(reason='no_eligible_inertia_node')
    loss = excess_loss(nodes, available)
    selected = [i for i in available if loss[i] <= cutoff]
    padding = plan['profile']['expand_grid_neighbors']
    padded = sorted({j for i in selected for j in range(max(0, i-padding), min(len(nodes), i+padding+1))})
    if any(j not in loss for j in padded):
        return dict(reason='unresolved_neighbor')
    score = plan['score']
    tolerance = score['ratio_tolerance']
    multiplier = calibration['stiffness_multiplier']
    components = [dict(box(nodes[i]['theta'], nodes[i]['scales'], multiplier, tolerance, nominal),
                       rho_m2=nodes[i]['rho_m2'], excess_loss=loss[i]) for i in padded]
    merged = envelope(components, tolerance, score['kus_tolerance_exploratory'], nominal)
    return dict(merged, components=components, best_rho_m2=nodes[min(loss,key=loss.get)]['rho_m2'],
                nodes_selected=len(selected), nodes_padded=len(padded),
                rho_range_m2=[nodes[padded[0]]['rho_m2'],nodes[padded[-1]]['rho_m2']],
                grid_min_m2=nodes[0]['rho_m2'], grid_max_m2=nodes[-1]['rho_m2'],
                excess_loss_at_nominal=loss.get(nearest_node(nodes, nominal.inertia_kgm2/nominal.mass_kg)))


def score_region(region, reference, true_rho, nodes):
    if region['reason'] != 'region':
        return region
    ref = np.asarray(reference)
    pair_components = [item for item in region['components']
                       if np.all(np.asarray(item['lower']) <= ref[:2]) and np.all(ref[:2] <= np.asarray(item['upper']))]
    covered = bool(pair_components)
    ku_covered = any(item['ku_bounds'][0] <= ref[2] <= item['ku_bounds'][1] for item in pair_components)
    same_rho = nodes[nearest_node(nodes, true_rho)]['rho_m2'] if nodes else None
    admissible_rhos = {item.get('rho_m2') for item in region['components'] if 'rho_m2' in item}
    errors = 100 * (np.asarray([*region['value'], region['ku']])/ref - 1.)
    return dict(region, true_pair_contained=covered, true_rho_node_contained=same_rho in admissible_rhos
                if admissible_rhos else None, true_ku_contained=ku_covered, point_error_pct=errors.tolist(),
                false_narrow=bool(region['narrow'] and not covered), confirms_both=bool(region['narrow'] and covered),
                confirms_three=bool(region['narrow'] and region['ku_narrow'] and ku_covered))
