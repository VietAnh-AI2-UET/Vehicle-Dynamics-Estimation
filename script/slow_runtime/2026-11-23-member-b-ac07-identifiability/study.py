"""Blind, post-capture identifiability study for the existing yaw integral model."""

import argparse
from collections import Counter
import csv
from dataclasses import replace
import gzip
import hashlib
import importlib.util
import json
from math import cos, pi
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.linalg import solve_triangular
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
BASE = HERE.parent / '2026-11-23-member-b-ac07-inertia'
spec = importlib.util.spec_from_file_location('ac07_inertia', BASE / 'compare.py')
paired = importlib.util.module_from_spec(spec)
spec.loader.exec_module(paired)
prior = paired.prior

from script.sim.scenarios import _steady_state_swa
from vde.yaw_integral_m6 import (
    YawIntegralConfig, YawWindow, bicycle_coefficients, integral_covariance,
    integral_jacobian, integral_residual, modulating_weights,
)


def with_rho(nominal, rho):
    return replace(nominal, inertia_kgm2=rho * nominal.mass_kg)


def rho_column(theta, window, nominal, weights):
    a, b, _ = weights
    cf, cr = theta
    lf, lr = nominal.lf_m, nominal.lr_m
    rho = nominal.inertia_kgm2 / nominal.mass_kg
    _, a0, b1, b0 = bicycle_coefficients(theta, window.mean_speed, nominal)
    da1 = -(lf * lf * cf + lr * lr * cr) / (rho**2 * window.mean_speed)
    return (da1 * b - a0 / rho * a) @ window.yaw + (b1 * b + b0 * a) @ window.steer / rho


class WindowFit:
    def __init__(self, window, nominal):
        self.window = window
        self.nominal = nominal
        self.scale = np.array([nominal.cf_n_per_rad / nominal.mass_kg,
                               nominal.cr_n_per_rad / nominal.mass_kg,
                               nominal.inertia_kgm2 / nominal.mass_kg])
        self.weights = modulating_weights(len(window.yaw), prior.PERIOD)
        _, (raw, speed, _) = integral_covariance(self.scale[:2], window, nominal, self.weights)
        self.chol = np.linalg.cholesky(2 * (np.asarray(raw) + np.asarray(speed)))

    def residual(self, point):
        nominal = with_rho(self.nominal, point[2])
        raw = integral_residual(point[:2], self.window, nominal, self.weights)
        return solve_triangular(self.chol, raw, lower=True)

    def jacobian(self, point):
        nominal = with_rho(self.nominal, point[2])
        lateral = integral_jacobian(point[:2], self.window, nominal, self.weights)
        inertia = rho_column(point[:2], self.window, nominal, self.weights)
        return solve_triangular(self.chol, np.column_stack([lateral, inertia]), lower=True)


def classify(point, singular, sigma_pct, normalized_rss, grid, grid_rss, best_rss, bounds, protocol):
    supported = np.flatnonzero(grid_rss <= best_rss + protocol['profile_rss_delta'])
    profile = grid[supported]
    reasons = []
    if np.any(point - bounds[0] <= 1e-5) or np.any(bounds[1] - point <= 1e-5):
        reasons.append('parameter_on_bound')
    singular_ratio = singular[-1] / singular[0] if singular[0] else 0.0
    if singular[-1] < protocol['min_scaled_singular'] or singular_ratio < protocol['min_singular_ratio']:
        reasons.append('weak_scaled_sensitivity')
    if sigma_pct is None or max(sigma_pct) > protocol['max_relative_sigma_pct']:
        reasons.append('local_sigma_too_large')
    if normalized_rss > protocol['max_residual_per_degree']:
        reasons.append('model_residual_too_large')
    # Disconnected components or grid edges must not masquerade as one tight interval.
    relative_tol = protocol['profile_relative_half_width_pct'] / 100
    if (len(profile) == 0 or supported[0] == 0 or supported[-1] == len(grid) - 1
            or np.any(np.diff(supported) != 1)
            or max(abs(profile / point[2] - 1)) > relative_tol):
        reasons.append('inertia_profile_broad_or_unresolved')
    return reasons, profile, float(singular_ratio)


def fit_window(window, nominal, protocol):
    model = WindowFit(window, nominal)
    config = YawIntegralConfig()
    rho_low, rho_high = protocol['inertia_ratio_bounds_m2']
    lower = np.array([config.lower_ratio, config.lower_ratio, rho_low])
    upper = np.array([config.upper_ratio, config.upper_ratio, rho_high])
    grid = np.unique(np.r_[np.linspace(rho_low, rho_high, protocol['inertia_grid_points']), model.scale[2]])
    optimizer = dict(ftol=1e-9, xtol=1e-9, gtol=1e-9, max_nfev=config.max_evaluations)
    profile = []
    for rho in grid:
        fit = least_squares(lambda ratios: model.residual([*ratios, rho]), model.scale[:2],
                            jac=lambda ratios: model.jacobian([*ratios, rho])[:, :2],
                            bounds=(lower[:2], upper[:2]), x_scale=model.scale[:2], **optimizer)
        if not fit.success:
            raise ValueError('bounded profile fit failed')
        profile.append(dict(rho=float(rho), ratios=fit.x.tolist(), rss=float(2 * fit.cost)))
    profile_best = min(profile, key=lambda item: item['rss'])
    fits = [least_squares(model.residual, start, jac=model.jacobian, bounds=(lower, upper),
                         x_scale=model.scale, **optimizer)
            for start in (model.scale, [*profile_best['ratios'], profile_best['rho']],
                          [*model.scale[:2], rho_low], [*model.scale[:2], rho_high])]
    best = min((fit for fit in fits if fit.success), key=lambda fit: fit.cost)
    _, singular, vectors = np.linalg.svd(best.jac * model.scale, full_matrices=False)
    rank = int(np.count_nonzero(singular > singular[0] * np.finfo(float).eps * max(best.jac.shape)))
    sigma_pct = None
    if rank == len(model.scale):
        covariance_scaled = (vectors.T / singular**2) @ vectors
        sigma_pct = 100 * np.sqrt(np.diag(covariance_scaled)) * model.scale / best.x
    rss = float(2 * best.cost)
    grid_rss = np.array([item['rss'] for item in profile])
    if rss > grid_rss.min() + 1e-7:
        raise ValueError('joint fit did not match the best profile value')
    rss_per_degree = rss / (len(best.fun) - len(best.x))
    # Include the continuous minimum so a narrow profile between grid nodes has support.
    support_order = np.argsort(np.r_[grid, best.x[2]])
    support_rho = np.r_[grid, best.x[2]][support_order]
    support_rss = np.r_[grid_rss, rss][support_order]
    reasons, compatible, ratio = classify(best.x, singular, sigma_pct, rss_per_degree, support_rho,
                                          support_rss, rss, (lower, upper), protocol)
    return dict(theta=best.x.tolist(), raw_rss=rss, normalized_rss=rss_per_degree, numeric_rank=rank,
                singular=singular.tolist(), singular_ratio=ratio,
                relative_sigma_pct=None if sigma_pct is None else sigma_pct.tolist(),
                profile=profile, rho_compatible_grid=compatible.tolist(), informative=not reasons, reasons=reasons)


def read_fits(folder):
    with gzip.open(folder / 'integral-fits.jsonl.gz', 'rt', encoding='utf-8') as f:
        return [record for record in map(json.loads, f) if record['window'] is not None]


def load_sources(folder, attempts, trace):
    required = {t for attempt in attempts for t in attempt['window']['source_times']}
    archive = folder / 'packets.jsonl.gz'
    sources = {}
    with gzip.open(archive, 'rt', encoding='utf-8') as f:
        for row, line in zip(trace, f, strict=True):
            t = float(row['t'])
            if t in required:
                digest = hashlib.sha256(line.encode('utf-8')).hexdigest()
                if digest != row['packet_sha256'] or row['upstream_M6_locked'] != 'True':
                    raise ValueError('raw packet and trace do not match')
                sources[t] = prior.link.raw_item(json.loads(line), digest, archive)
    if set(sources) != required:
        raise ValueError('incomplete original packet archive')
    return sources


def validate_window(saved, sources, nominal):
    config = YawIntegralConfig()
    times = saved['source_times']
    items = [sources[t] for t in times]
    end = items[-1]
    decision = end.m5
    if (len(times) != round(config.window_s / prior.PERIOD) + 1
            or not np.allclose(np.diff(times), prior.PERIOD, rtol=0, atol=1e-9)
            or (times[0], times[-1]) != (saved['start_t'], saved['end_t'])
            or not (decision.gate_open and decision.observation_added and decision.state_qualified
                    and decision.correction_qualified and not decision.prediction and not decision.degraded
                    and decision.valid_until_t is not None and decision.valid_until_t >= end.t)):
        raise ValueError('window lacks complete raw support or current M5 permission')
    for i, item in enumerate(items):
        expected = (saved['yaw'][i], saved['steer'][i], saved['speed'][i], saved['speed_source_times'][i],
                    saved['packet_digests'][i], saved['covariance_references'][i])
        actual = (item.yaw_rate.value, item.steering_wheel.value / nominal.steering_ratio, item.speed.value,
                  item.speed.source_t, item.m5.original_packet_sha256, item.m5.original_covariance_reference)
        signals = (item.yaw_rate, item.steering_wheel, item.speed)
        if (expected != actual or not all(s.valid for s in signals)
                or item.t != times[i] or item.yaw_rate.source_t != item.t or item.steering_wheel.source_t != item.t
                or not 0 <= item.t - item.speed.source_t <= config.source_max_age_s + 1e-9
                or not item.sensors.valid_at(end.sensors.binding, item.t)
                or item.parameters.version != 0 or item.parameters.owner != 'M6.nominal_only'
                or (item.frame_id.session_id, item.frame_id.sensor_epoch, item.m3_epoch, item.clock_id)
                != (end.frame_id.session_id, end.frame_id.sensor_epoch, end.m3_epoch, end.clock_id)
                or (item.frame_id, item.m3_epoch, item.clock_id, item.t)
                != (item.m5.frame_id, item.m5.m3_epoch, item.m5.clock_id, item.m5.t)
                or end.frame_id.cycle_id - item.frame_id.cycle_id != len(items) - 1 - i):
            raise ValueError('source timestamps, identity or evidence do not match')
    if saved['mean_speed'] != float(np.mean(saved['speed'])):
        raise ValueError('mean speed does not match raw history')
    return YawWindow(**dict(saved, input_evidence=end))


def analyze(folder, output, protocol):
    result = []
    with prior.estimation_guard():
        runtime = prior.read_json(folder / 'runtime.json')
        nominal = prior.NominalVehicleParameters(**runtime['nominal'])
        trace_path = folder / 'trace.csv'
        if prior.link.sha(trace_path) != runtime['trace_sha256']:
            raise ValueError('captured trace digest mismatch')
        trace = prior.table(trace_path)
        attempts = read_fits(folder)
        sources = load_sources(folder, attempts, trace)
        for attempt in attempts:
            window = validate_window(attempt['window'], sources, nominal)
            local = fit_window(window, nominal, protocol)
            result.append(dict(start_t=window.start_t, end_t=window.end_t,
                               original_update=attempt['updated'], original_reason=attempt['reason'], **local))
        prior.write_json(output, result)
    return result


def multisine_command(original, time, amplitude, maneuver):
    elapsed = time - maneuver['start_s']
    if elapsed <= 0:
        return original
    crossfade = (1 - cos(pi * min(elapsed / maneuver['crossfade_s'], 1))) / 2
    phase = 2 * pi * np.asarray(maneuver['frequency_hz']) * elapsed + maneuver['phase_rad']
    new = amplitude * np.dot(maneuver['amplitude_shares'], np.sin(phase))
    return float((1 - crossfade) * original + crossfade * new)


def fresh_capture(folder, case, base_protocol, maneuver):
    if maneuver is None:
        config, dataset = paired.generate_arm(folder, case, base_protocol, 'fixed_iz')
    else:
        original = prior.m10.driver_input

        def driver(config, vehicle, state):
            default = original(config, vehicle, state)
            if state.t <= maneuver['start_s']:
                return default
            amplitude = _steady_state_swa(vehicle, default.v_target, config.scenario.ay_target)
            command = multisine_command(default.delta_sw_cmd, state.t, amplitude, maneuver)
            return replace(default, delta_sw_cmd=command)

        with patch.object(prior.m10, 'driver_input', driver):
            config, dataset = paired.generate_arm(folder, case, base_protocol, 'fixed_iz')
    trace = folder / 'trace'
    acquisition = prior.link.IntegratedProfile(**base_protocol['sensor_profile'])
    prior.capture(trace, dataset, case['name'], base_protocol['vehicle'], acquisition)
    return config, dataset, trace


def stats(values):
    return dict(zip(('min', 'median', 'max'), np.percentile(values, [0, 50, 100], axis=0).tolist())) if len(values) else None


def summarize(fits, score, protocol):
    event = score['event']
    post = [fit for fit in fits if fit['start_t'] >= event['t']]
    plant = np.array([*event['after'][:2], event['rho_plant_after']])
    best_case = max(post, key=lambda fit: fit['singular'][-1]) if post else None
    sources = {i for fit in post for i in range(round(fit['start_t'] / prior.PERIOD),
                                               round(fit['end_t'] / prior.PERIOD) + 1)}
    disjoint, last_end = 0, -np.inf
    for fit in post:
        if fit['start_t'] > last_end:
            disjoint += 1
            last_end = fit['end_t']
    true_rho, nominal_rho = plant[2], event['rho_estimator']
    profile_by_truth = [min(fit['profile'], key=lambda row: abs(row['rho'] - true_rho)) for fit in post]
    profile_at_nominal = [next(row for row in fit['profile'] if row['rho'] == nominal_rho) for fit in post]
    objectives = [nom['rss'] - near['rss'] for nom, near in zip(profile_at_nominal, profile_by_truth)]
    fit_error = [100 * (np.asarray(fit['theta']) / plant - 1) for fit in post]
    error_all_in_band = [bool(np.max(abs(error)) <= 10) for error in fit_error]
    spans_both = 0
    delta = protocol['profile_rss_delta']
    for fit, nom, near in zip(post, profile_at_nominal, profile_by_truth):
        if max(nom['rss'], near['rss']) <= fit['raw_rss'] + delta:
            spans_both += 1
    return dict(total_windows=len(fits), full_post_event_windows=len(post),
                distinct_post_event_gyro_samples=len(sources), disjoint_post_event_windows=disjoint,
                informative_post_event_windows=sum(fit['informative'] for fit in post),
                original_post_event_window_updates=sum(fit['original_update'] for fit in post),
                post_event_window_rejections=dict(Counter(reason for fit in post for reason in fit['reasons'])),
                numeric_rank_counts=dict(Counter(fit['numeric_rank'] for fit in post)),
                scaled_min_singular=stats([fit['singular'][-1] for fit in post]),
                scaled_singular_ratio=stats([fit['singular_ratio'] for fit in post]),
                relative_sigma_pct=stats([fit['relative_sigma_pct'] for fit in post if fit['relative_sigma_pct'] is not None]),
                normalized_rss=stats([fit['normalized_rss'] for fit in post]),
                post_event_fit_error_pct=stats(fit_error), windows_all_three_within_10pct=sum(error_all_in_band),
                near_true_rho_grid_m2=profile_by_truth[0]['rho'] if post else None,
                nominal_minus_near_truth_grid_rss=stats(objectives), profiles_compatible_with_both=spans_both,
                best_information_window=None if best_case is None else {k: v for k, v in best_case.items() if k != 'profile'},
                event=event, methods=score['methods'], post_event_reasons=score['post_event_reasons'])


def verify_pair(sweep, multi, event):
    sweep_config, sweep_data, sweep_trace = sweep
    _, multi_data, multi_trace = multi
    name = sweep_data.name
    left, right = [prior.table(folder / (name + '-ego.csv')) for folder in (sweep_data, multi_data)]
    _, vehicle, _ = prior.load_inputs(sweep_config)
    # M10 exports motor torque from two centered derivatives shifted by EPS delay.
    # This auxiliary column is outside the estimator inputs and can see future steer.
    torque_exceptions = []
    for a, b in zip(left, right, strict=True):
        t = float(a['t'])
        if t <= event and a != b:
            assert t >= event - vehicle.tau_d - 2 * prior.PERIOD
            assert {key for key in a if a[key] != b[key]} == {'Steering motor torque'}
            torque_exceptions.append(t)
    traces = [prior.table(folder / 'trace.csv') for folder in (sweep_trace, multi_trace)]
    assert all(a == b for a, b in zip(*traces, strict=True) if float(a['t']) <= event)
    ground_left, ground_right = [prior.table(folder / (name + '-gt.csv')) for folder in (sweep_data, multi_data)]
    assert all(a['t'] == b['t'] for a, b in zip(ground_left, ground_right, strict=True))
    for a, b in zip(ground_left, ground_right):
        t = float(a['t'])
        if t <= event and a != b:
            assert t == event and {key for key in a if a[key] != b[key]} == {'Steering robot acceleration'}
    after = [(a, b) for a, b in zip(ground_left, ground_right) if float(a['t']) > event]
    peak = [max(abs(float(row['Steering robot command'])) for row in rows) for rows in zip(*after)]
    assert any(a['Steering robot command'] != b['Steering robot command'] for a, b in after)
    return dict(identical_prefix_frames=sum(float(row['t']) <= event for row in left),
                identical_prefix_estimator_trace=True, eps_motor_torque_export_exceptions_t=torque_exceptions,
                peak_abs_post_event_command_deg=peak)


def main(output):
    output.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    protocol = prior.read_json(HERE / 'protocol.json')
    base_protocol = prior.read_json(paired.PREVIOUS / 'protocol.json')
    archive = (HERE / protocol['archived_run']).resolve()
    sources = [HERE / 'protocol.json', Path(__file__), BASE / 'compare.py',
               prior.RESEARCH / 'vde/yaw_integral_m6.py', paired.PREVIOUS / 'replay.py']
    for seed_dir in sorted(archive.glob('seed-*')):
        for arm in sorted(seed_dir.glob('fixed_iz*')):
            sources.extend(arm / 'trace' / name for name in
                           ('runtime.json', 'trace.csv', 'packets.jsonl.gz', 'integral-fits.jsonl.gz'))
    hashes = {str(path): prior.link.sha(path) for path in sources}
    prior.write_json(output / 'frozen.json', dict(protocol=protocol, base_protocol=base_protocol, sha256=hashes))
    profiles_out = output / 'window-fits'
    profiles_out.mkdir()
    archived_fits = {}
    for seed_dir in sorted(archive.glob('seed-*')):
        for arm in sorted(seed_dir.glob('fixed_iz*')):
            key = seed_dir.name, arm.name
            print(f'Analyzing archive {key}', flush=True)
            archived_fits[key] = analyze(arm / 'trace', profiles_out / ('-'.join(key) + '.json'), protocol)
    captured = prior.read_json(archive / 'summary.json')['runs']
    assert len(archived_fits) == len(captured) == 4
    archived = [dict(seed=run['seed'], policy=run['policy'], maneuver='sweep',
                     trace=run['trace'], **summarize(archived_fits[(f'seed-{run["seed"]}', run['policy'])], run, protocol))
                for run in captured]
    fresh, pair_checks = [], []
    if any(run['informative_post_event_windows'] == 0 for run in archived):
        base_case = next(case for case in base_protocol['cases'] if case['name'] == protocol['load_case'])
        captures = {}
        for seed in protocol['fresh_seeds']:
            case = dict(base_case, seed=seed)
            for name in protocol['maneuvers']:
                print(f'Capturing fresh seed {seed} {name}', flush=True)
                maneuver = protocol['maneuvers'][name] if name == 'multisine' else None
                captures[seed, name] = fresh_capture(output / f'fresh-{seed}' / name, case, base_protocol, maneuver)
        fit_sets = {}
        for (seed, name), (_, _, trace) in captures.items():
            print(f'Analyzing fresh seed {seed} {name}', flush=True)
            fit_sets[seed, name] = analyze(trace, profiles_out / f'fresh-{seed}-{name}.json', protocol)
        for (seed, name), (config, dataset, trace) in captures.items():
            policy = protocol['fixed_plant_policy']
            score = paired.score_load(trace, dataset, config, dict(base_case, seed=seed), policy, base_protocol['thresholds'])
            fresh.append(dict(seed=seed, policy=policy, maneuver=name, data=str(dataset), trace=str(trace),
                              **summarize(fit_sets[seed, name], score, protocol)))
        for seed in protocol['fresh_seeds']:
            pair_checks.append(dict(seed=seed, **verify_pair(captures[seed, 'sweep'], captures[seed, 'multisine'],
                                                            base_case['event'][0])))

    assert all(prior.link.sha(Path(path)) == digest for path, digest in hashes.items())
    assert paired.workspace_snapshot() == snapshot
    result = dict(archive=archived, fresh=fresh, fresh_pair_checks=pair_checks, fit_closed_before_reference=True,
                  diagnostic_parameter_updates=0, M3_nominal_fixed=True, UI_M6_locked=True)
    prior.write_json(output / 'summary.json', result)
    write_table(output, archived, fresh)


def write_table(output, archived, fresh):
    header = ('dataset', 'seed', 'inertia_policy', 'maneuver', 'post_event_windows', 'informative',
              'distinct_gyro_samples', 'm5_open_s', 'median_scaled_min_singular', 'median_sigma_cf_pct',
              'median_sigma_cr_pct', 'median_sigma_rho_pct', 'original_rls_AC07', 'original_integral_AC07')
    with (output / 'comparison.csv').open('x', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for label, runs in (('archive', archived), ('fresh', fresh)):
            for run in runs:
                rls, integral = run['methods']['rls'], run['methods']['integral']
                sigmas = (run['relative_sigma_pct'] or {}).get('median', [None] * 3)
                writer.writerow((label, run['seed'], run['policy'], run['maneuver'], run['full_post_event_windows'],
                                 run['informative_post_event_windows'], run['distinct_post_event_gyro_samples'],
                                 integral['post_event_gate_open_s'],
                                 (run['scaled_min_singular'] or {}).get('median'), *sigmas,
                                 rls['pass_ratio_event'], integral['pass_ratio_event']))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    main(parser.parse_args().output.resolve())
