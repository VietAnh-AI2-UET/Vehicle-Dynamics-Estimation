"""Causal fixed-inertia joint fits on distinct windows from original M5 decisions."""

import argparse
from collections import Counter, deque
import csv
from dataclasses import replace
import gzip
import importlib.util
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.linalg import block_diag
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
BASIS = HERE.parent / '2026-11-23-member-b-ac07-identifiability'
spec = importlib.util.spec_from_file_location('ac07_identifiability', BASIS / 'study.py')
base = importlib.util.module_from_spec(spec)
spec.loader.exec_module(base)
paired, prior = base.paired, base.prior

from vde.yaw_integral_m6 import (
    YawIntegralConfig, integral_covariance, integral_jacobian, integral_residual, modulating_weights,
)

CONFIG = YawIntegralConfig()
WEIGHTS = modulating_weights(round(CONFIG.window_s / prior.PERIOD) + 1, prior.PERIOD)


def compatible(a, b, protocol):
    x, y = a.input_evidence, b.input_evidence
    return (a.end_t < b.start_t and max(a.speed_source_times) < min(b.speed_source_times)
            and x.m3_epoch == y.m3_epoch and x.sensors == y.sensors and x.sensors.binding == y.sensors.binding
            and x.steering_sigma_rad == y.steering_sigma_rad and x.rho_relative_sigma == y.rho_relative_sigma
            and x.speed_wheel_noise_independent is True and y.speed_wheel_noise_independent is True
            and abs(a.mean_speed - b.mean_speed) <= protocol['group_speed_span_mps'])


def select_windows(history, count, protocol):
    newest = history[-1]
    group = [newest]
    for older in reversed(tuple(history)[:-1]):
        if newest.end_t - older.start_t > protocol['history_max_s'] + 1e-9:
            break
        if all(compatible(older, newer, protocol) for newer in group):
            group.append(older)
        if len(group) == count:
            return group[::-1]
    return None


def stack_covariance(theta, windows, nominal):
    raw_and_speed, inertia_direction = [], []
    rho = nominal.inertia_kgm2 / nominal.mass_kg
    for window in windows:
        _, (raw, speed, _) = integral_covariance(theta, window, nominal, WEIGHTS)
        raw_and_speed.append(np.asarray(raw) + np.asarray(speed))
        inertia_direction.append(rho * window.input_evidence.rho_relative_sigma *
                                 base.rho_column(theta, window, nominal, WEIGHTS))
    direction = np.concatenate(inertia_direction)
    covariance = 3 * (block_diag(*raw_and_speed) + np.outer(direction, direction))
    return (covariance + covariance.T) / 2


def fit(windows, nominal, start):
    scale = np.array([nominal.cf_n_per_rad, nominal.cr_n_per_rad]) / nominal.mass_kg
    theta = np.array(start)

    def residual(x):
        return np.concatenate([integral_residual(x, window, nominal, WEIGHTS) for window in windows])

    def jacobian(x):
        return np.vstack([integral_jacobian(x, window, nominal, WEIGHTS) for window in windows])

    for _ in range(CONFIG.reweight_passes):
        chol = np.linalg.cholesky(stack_covariance(theta, windows, nominal))
        candidate = least_squares(lambda x: np.linalg.solve(chol, residual(x)), theta,
                                  jac=lambda x: np.linalg.solve(chol, jacobian(x)), x_scale=scale,
                                  bounds=(CONFIG.lower_ratio, CONFIG.upper_ratio), max_nfev=CONFIG.max_evaluations,
                                  ftol=1e-9, xtol=1e-9, gtol=1e-9)
        if not candidate.success:
            raise ValueError('optimizer did not converge')
        theta = candidate.x
    raw = residual(theta)
    noise = stack_covariance(theta, windows, nominal)
    chol = np.linalg.cholesky(noise)
    weighted_jac = np.linalg.solve(chol, jacobian(theta))
    singular = np.linalg.svd(weighted_jac * scale, compute_uv=False)
    normalized = float(np.linalg.norm(np.linalg.solve(chol, raw))**2 / (len(raw) - len(theta)))
    marginal = []
    for i in range(len(windows)):
        piece = slice(i * 4, (i + 1) * 4)
        z = np.linalg.solve(np.linalg.cholesky(noise[piece, piece]), raw[piece])
        marginal.append(float(z @ z / 2))
    reason, covariance = 'updated', None
    if min(theta - CONFIG.lower_ratio) < 1e-5 or min(CONFIG.upper_ratio - theta) < 1e-5:
        reason = 'candidate_active_parameter_bound'
    elif singular[-1] < CONFIG.min_relative_singular or singular[-1] / singular[0] < CONFIG.min_singular_ratio:
        reason = 'insufficient_two_ratio_information'
    elif max(normalized, *marginal) > CONFIG.max_normalized_residual:
        reason = 'group_or_window_residual_inconsistent'
    else:
        covariance = np.linalg.inv(weighted_jac.T @ weighted_jac)
        covariance = (covariance + covariance.T) / 2
        if not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance).min() <= 0:
            raise ValueError('invalid parameter covariance')
    return dict(theta=theta.tolist(), covariance=None if covariance is None else covariance.tolist(), reason=reason,
                singular=singular.tolist(), normalized_residual=normalized, marginal_residual=marginal)


def stable_fit(windows, nominal, start):
    try:
        return fit(windows, nominal, start)
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return dict(reason='numeric_fit_failure')


def omitted_fits(windows, nominal, result):
    points = []
    for i, window in enumerate(windows):
        omitted = stable_fit(windows[:i] + windows[i+1:], nominal, result['theta'])
        change = None
        if 'theta' in omitted:
            change = (100 * (np.asarray(omitted['theta']) / result['theta'] - 1)).tolist()
        points.append(dict(omitted_end_t=window.end_t, relative_shift_pct=change, reason=omitted['reason']))
    return points


def add_trajectory(row, method, theta, covariance, count, reason, windows, nominal):
    cf, cr = theta
    row.update({method + '_' + key: value for key, value in dict(
        Cf_m=cf, Cr_m=cr, K_us=(nominal.lr_m / cf - nominal.lf_m / cr) / (nominal.lf_m + nominal.lr_m),
        updated=reason == 'updated', updates=count, reason=reason, covariance=json.dumps(covariance),
        sigma_cf=covariance[0][0]**.5, sigma_cr=covariance[1][1]**.5,
        support_begin=windows[0].start_t if windows else '', support_end=windows[-1].end_t if windows else '').items()})


def replay(folder, original, protocol):
    folder.mkdir(parents=True)
    with prior.estimation_guard():
        runtime = prior.read_json(original / 'runtime.json')
        nominal = prior.NominalVehicleParameters(**runtime['nominal'])
        trace = original / 'trace.csv'
        digest = prior.link.sha(trace)
        assert digest == runtime['trace_sha256']
        rows = prior.table(trace)
        attempts = base.read_fits(original)
        sources = base.load_sources(original, attempts, rows)
        entries = {saved['window']['end_t']: saved['window'] for saved in attempts}
        assert len(entries) == len(attempts)
        methods = {name: value for name, value in protocol['methods'].items() if value > 1}
        initial = runtime['initial']['integral']
        states = {name: (initial['theta'], initial['covariance'], 0) for name in methods}
        history = deque()
        with (
            (folder / 'trace.csv').open('x', encoding='utf-8', newline='') as file,
            gzip.open(folder / 'groups.jsonl.gz', 'xt', encoding='utf-8') as details,
        ):
            writer = None
            for row in rows:
                t = float(row['t'])
                current = entries.get(t)
                while history and t - history[0].start_t > protocol['history_max_s'] + 1e-9:
                    history.popleft()
                if current:
                    assert row['gate_open'] == 'True' and row['state_qualified'] == 'True'
                    assert row['upstream_M6_locked'] == 'True' and row['m3_parameter_version'] == '0'
                    history.append(base.validate_window(current, sources, nominal))
                for method, count in methods.items():
                    theta, covariance, updates = states[method]
                    reason, group = 'no_original_attempt:' + row['integral_reason'], None
                    if current:
                        group = select_windows(history, count, protocol)
                        reason = 'insufficient_disjoint_history'
                        if group:
                            result = stable_fit(group, nominal, theta)
                            reason = result['reason']
                            record = dict(method=method, t=t, windows=[[w.start_t, w.end_t] for w in group],
                                          latest_packet=group[-1].packet_digests[-1], **result)
                            if reason == 'updated':
                                record['omitted_fits'] = omitted_fits(group, nominal, result)
                                theta, covariance, updates = result['theta'], result['covariance'], updates + 1
                                states[method] = theta, covariance, updates
                            details.write(json.dumps(record, allow_nan=False) + '\n')
                    add_trajectory(row, method, theta, covariance, updates, reason, group, nominal)
                if writer is None:
                    writer = csv.DictWriter(file, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
        prior.write_json(folder / 'frozen-traces.json', dict(original=str(original), original_trace_sha256=digest,
            joint_trace_sha256=prior.link.sha(folder / 'trace.csv'), group_trace_sha256=prior.link.sha(folder / 'groups.jsonl.gz')))


def generate(folder, case, protocol, maneuver, policy):
    original = prior.m10.driver_input

    def driver(config, vehicle, state):
        command = original(config, vehicle, state)
        if state.t <= maneuver['start_s']:
            return command
        amp = base._steady_state_swa(vehicle, command.v_target, config.scenario.ay_target)
        steer = base.multisine_command(command.delta_sw_cmd, state.t, amp, maneuver)
        return replace(command, delta_sw_cmd=steer)

    with patch.object(prior.m10, 'driver_input', driver):
        config, dataset = paired.generate_arm(folder, case, protocol, policy)
    source = folder / 'source'
    prior.capture(source, dataset, case['name'], protocol['vehicle'],
                  prior.link.IntegratedProfile(**protocol['sensor_profile']))
    return config, dataset, source


def load_group_trace(folder):
    sealed = prior.read_json(folder / 'frozen-traces.json')
    for name, key in (('trace.csv', 'joint_trace_sha256'), ('groups.jsonl.gz', 'group_trace_sha256')):
        assert prior.link.sha(folder / name) == sealed[key]
    rows = prior.table(folder / 'trace.csv')
    with gzip.open(folder / 'groups.jsonl.gz', 'rt', encoding='utf-8') as f:
        groups = list(map(json.loads, f))
    return rows, groups


def audit_holds(rows, methods):
    last = rows[0]
    for row in rows[1:]:
        for name in methods:
            if row[name + '_updated'] == 'True':
                assert row['gate_open'] == 'True' and row['upstream_M6_locked'] == 'True'
                assert int(row[name + '_updates']) == int(last[name + '_updates']) + 1
            else:
                assert all(row[name + '_' + key] == last[name + '_' + key]
                           for key in ('Cf_m', 'Cr_m', 'covariance', 'updates'))
        last = row


def score_event(folder, original_score, source, thresholds):
    rows, groups = load_group_trace(folder)
    audit_holds(rows, ('pair', 'triple'))
    stamp = np.array([float(row['t']) for row in rows])
    gate = np.array([row['gate_open'] == 'True' for row in rows])
    event = original_score['event']
    t = event['t']
    pre, post = np.asarray(event['before']), np.asarray(event['after'])
    truth = np.where((stamp >= t)[:, None], post, pre)
    change = post[:2] - pre[:2]
    initial = np.array(prior.read_json(source / 'runtime.json')['initial']['integral']['theta'])
    methods = dict(original_score['methods'])
    summaries = {}
    for name in ('pair', 'triple'):
        methods[name] = prior.score_event(rows, truth, gate, stamp, t, thresholds, change != 0, change, initial, name,
                                          'mass_before' in event)
        fits = [g for g in groups if g['method'] == name and g['t'] >= t]
        accepted = [g for g in fits if g['reason'] == 'updated']
        pure = [g for g in accepted if g['windows'][0][0] >= t]
        leave_out = [abs(np.asarray(x['relative_shift_pct'])) for g in pure for x in g['omitted_fits']
                     if x['relative_shift_pct'] is not None]
        end_group = accepted[-1] if accepted else None
        summaries[name] = dict(
            attempt_reasons=dict(Counter(g['reason'] for g in fits)), kept_pure_post_event=len(pure),
            post_event_trace_reasons=dict(Counter(row[name + '_reason'] for row, stamp_t in zip(rows, stamp)
                                                  if stamp_t >= t)),
            max_absolute_leave_one_out_shift_pct=np.max(leave_out, axis=0).tolist() if leave_out else None,
            median_absolute_leave_one_out_shift_pct=np.median(leave_out, axis=0).tolist() if leave_out else None,
            end_accepted_group=None if end_group is None else end_group['windows'])
    return dict(event=event, methods=methods, groups=summaries, trace=str(folder / 'trace.csv'))


def score_straight(folder, original_score, gtpath, case, thresholds):
    rows, _ = load_group_trace(folder)
    audit_holds(rows, ('pair', 'triple'))
    for row in rows:
        for name, source in (('integral', 'pair'), ('rls', 'triple')):
            for suffix in ('Cf_m', 'Cr_m', 'updated', 'updates', 'covariance'):
                row[name + '_' + suffix] = row[source + '_' + suffix]
    result = prior.score_straight(rows, prior.table(gtpath), case['straight_window'], thresholds,
                                  'steering_taper_s' in case)
    return dict(straight={**original_score['straight'],
                          'methods': {**original_score['straight']['methods'],
                                      'pair': result['methods']['integral'], 'triple': result['methods']['rls']},
                          'passes': {**original_score['straight']['passes'],
                                     'pair': result['passes']['integral'], 'triple': result['passes']['rls']}},
                trace=str(folder / 'trace.csv'))


def write_table(output, fresh, regression):
    with (output / 'comparison.csv').open('x', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('case', 'seed', 'plant_policy', 'method', 'pass', 'Cf_error_pct', 'Cr_error_pct',
                         'K_us_error_pct', 'sigma_Cf', 'sigma_Cr', 'RMSE_Cf_pct', 'RMSE_Cr_pct', 'RMSE_K_us_pct',
                         'post_updates', 'pre_event_support_updates', 'gate_open_s', 'joint_coverage',
                         'required_band_coverage', 'stable_confirmation_wall_s', 'stable_confirmation_gate_s',
                         'time_target_status'))
        for item in [*fresh, *regression]:
            if 'methods' not in item:
                continue
            for name, score in item['methods'].items():
                stable = score['sustained_until_end'] or {}
                writer.writerow((item['name'], item.get('seed'), item.get('policy'), name, score['pass_ratio_event'],
                                 *score['final_error_pct'], *score['sigma_final'], *score['post_event_rmse_pct'],
                                 score['post_event_updates'], score['updates_with_pre_event_support'],
                                 score['post_event_gate_open_s'], score['joint_10pct_coverage'],
                                 score['required_band_coverage'], stable.get('confirmation_wall_s'),
                                 stable.get('confirmation_gate_open_s'), score['time_target_status']))


def main(output):
    output.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    protocol = prior.read_json(HERE / 'protocol.json')
    basis_path = (HERE / protocol['basis']).resolve()
    maneuver = prior.read_json(basis_path)['maneuvers']['multisine']
    base_protocol = prior.read_json(paired.PREVIOUS / 'protocol.json')
    thresholds = base_protocol['thresholds']
    sources = [Path(__file__), HERE / 'protocol.json', basis_path, BASIS / 'study.py', paired.PREVIOUS / 'replay.py',
               paired.PREVIOUS / 'protocol.json', prior.RESEARCH / 'vde/yaw_integral_m6.py']
    regressions_archive = BASIS / 'run-verified-03/regression'
    scopes = [case for case in base_protocol['cases'] if case['name'] in protocol['regression_cases']]
    for case in scopes:
        sources.extend(regressions_archive / case['name'] / name
                       for name in ('runtime.json', 'trace.csv', 'packets.jsonl.gz', 'integral-fits.jsonl.gz'))
    hashes = {str(path): prior.link.sha(path) for path in sources}
    prior.write_json(output / 'frozen.json', dict(protocol=protocol, maneuver=maneuver, sha256=hashes))
    ac07 = next(case for case in base_protocol['cases'] if case['name'] == protocol['case'])
    fresh, regression = {}, []
    for seed in protocol['validation_seeds']:
        case = dict(ac07, seed=seed)
        for policy in protocol['plant_policies']:
            folder = output / f'seed-{seed}' / policy
            print(f'Capture {seed} {policy}', flush=True)
            config, data, original = generate(folder, case, base_protocol, maneuver, policy)
            joint = folder / 'joint'
            replay(joint, original, protocol)
            fresh[seed, policy] = config, data, original, joint
    for case in scopes:
        name = case['name']
        original, joint = regressions_archive / name, output / 'regression' / name / 'joint'
        print(f'Replay control {name}', flush=True)
        replay(joint, original, protocol)
        regression.append((case, original, joint))
    # All estimate files are now sealed. Simulation schedule and reference are scoring inputs only.
    scores, checks, controls = [], [], []
    for seed in protocol['validation_seeds']:
        pair_scores = []
        for policy in protocol['plant_policies']:
            config, data, original, joint = fresh[seed, policy]
            reference = paired.score_load(original, data, config, dict(ac07, seed=seed), policy, thresholds)
            pair_scores.append(reference)
            result = score_event(joint, reference, original, thresholds)
            scores.append(dict(seed=seed, policy=policy, name=ac07['name'], data=str(data), **result))
        checks.append(paired.compare_pair(*pair_scores, ac07['name']))
    for case, original, joint in regression:
        name = case['name']
        data = paired.PREVIOUS_RUN / 'datasets' / name
        baseline = prior.read_json(original / 'metrics.json')
        if 'straight' in baseline:
            result = score_straight(joint, baseline, data / (name + '-gt.csv'), case, thresholds)
        else:
            result = score_event(joint, baseline, original, thresholds)
        controls.append(dict(name=name, **result))
    assert all(prior.link.sha(Path(path)) == digest for path, digest in hashes.items())
    assert snapshot == paired.workspace_snapshot()
    prior.write_json(output / 'summary.json', dict(fresh=scores, regression=controls, paired_checks=checks,
                                                 M3_nominal_fixed=True, UI_M6_locked=True,
                                                 estimate_files_closed_before_scoring=True))
    write_table(output, scores, controls)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    main(parser.parse_args().output.resolve())
