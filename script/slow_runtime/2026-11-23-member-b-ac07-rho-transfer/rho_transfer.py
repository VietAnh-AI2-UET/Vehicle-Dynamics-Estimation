"""Blind inertia profiling and transfer checks on sealed, distinct AC-07 windows."""

import argparse
from collections import defaultdict
from dataclasses import dataclass
import importlib.util
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

HERE = Path(__file__).resolve().parent
JOINT = HERE.parent / '2026-11-23-member-b-ac07-disjoint'
spec = importlib.util.spec_from_file_location('disjoint_fit', JOINT / 'run_study.py')
joint = importlib.util.module_from_spec(spec)
spec.loader.exec_module(joint)
base, paired, prior = joint.base, joint.paired, joint.prior


def tick(time):
    return round(time / prior.PERIOD)


def in_support(cycle, windows, sector, protocol):
    start, end = map(tick, sector)
    anchor = tick(protocol['phase_origin_s']) + cycle * tick(protocol['phase_period_s'])
    for window in windows:
        left = min(tick(window['start_t']), tick(min(window['speed_source_times'])))
        right = max(tick(window['end_t']), tick(max(window['speed_source_times'])))
        if not anchor + start <= left <= right < anchor + end:
            return False
    return True


def support_keys(windows):
    gyro = {tick(t) for w in windows for t in w['source_times']}
    speed = {tick(t) for w in windows for t in w['speed_source_times']}
    return {('gyro_steer', t) for t in gyro} | {('speed', t) for t in speed}


def selection(groups, by_end, seed, protocol):
    schedule = [
        ('train', protocol['train_cycles'], protocol['fit_phase_s'])] if seed == protocol['train_seed'] else []
    schedule.extend((('repeat_phase', protocol['test_cycles'], protocol['fit_phase_s']),
                     ('unseen_phase', protocol['test_cycles'], protocol['held_out_phase_s'])))
    chosen, seen = {}, set()
    for name, cycles, sector in schedule:
        chosen[name] = []
        for cycle in cycles:
            for group in groups:
                windows = [by_end[end] for _, end in group['windows']]
                if not in_support(cycle, windows, sector, protocol):
                    continue
                assert [[w['start_t'], w['end_t']] for w in windows] == group['windows']
                keys = support_keys(windows)
                if seen & keys:
                    continue
                seen.update(keys)
                chosen[name].append((cycle, group, windows))
                break
        if not chosen[name]:
            raise ValueError(f'no complete group for {seed}, {name}')
    return chosen


@dataclass(frozen=True)
class SampleGroup:
    cycle: int
    original: dict
    windows: tuple


def load_groups(folder, seed, protocol):
    source = folder / 'source'
    estimate = folder / 'joint'
    runtime = prior.read_json(source / 'runtime.json')
    source_trace = source / 'trace.csv'
    if prior.link.sha(source_trace) != runtime['trace_sha256']:
        raise ValueError('archive source trace differs from its sealed digest')
    nominal = prior.NominalVehicleParameters(**runtime['nominal'])
    _, records = joint.load_group_trace(estimate)
    groups = [r for r in records if r['method'] == 'triple']
    groups.sort(key=lambda record: record['t'])
    fits = base.read_fits(source)
    by_end = {r['window']['end_t']: r['window'] for r in fits}
    assert len(by_end) == len(fits)
    chosen = selection(groups, by_end, seed, protocol)
    unique_ends = {w['end_t'] for entries in chosen.values() for _, _, windows in entries for w in windows}
    require = [r for r in fits if r['window']['end_t'] in unique_ends]
    raw_trace = prior.table(source_trace)
    raw = base.load_sources(source, require, raw_trace)
    result = {}
    for name, selected in chosen.items():
        result[name] = []
        for cycle, original, archived in selected:
            windows = tuple(base.validate_window(w, raw, nominal) for w in archived)
            assert windows[-1].packet_digests[-1] == original['latest_packet']
            assert windows[-1].end_t - windows[0].start_t <= 8 + 1e-9
            assert all(joint.compatible(a, b, {'group_speed_span_mps': .5})
                       for i, a in enumerate(windows) for b in windows[i+1:])
            result[name].append(SampleGroup(cycle, original, windows))
    return nominal, result, runtime


class PooledFit:
    def __init__(self, windows, nominal):
        self.windows = tuple(base.WindowFit(window, nominal) for window in windows)
        self.scale = self.windows[0].scale

    def residual(self, theta, rho):
        return np.concatenate([w.residual([*theta, rho]) for w in self.windows])

    def jacobian(self, theta, rho):
        return np.vstack([w.jacobian([*theta, rho]) for w in self.windows])

    def fit(self, rho):
        config = joint.CONFIG
        solution = least_squares(self.residual, self.scale[:2], jac=lambda x, v: self.jacobian(x, v)[:, :2],
                                 args=(rho,), bounds=(config.lower_ratio, config.upper_ratio), x_scale=self.scale[:2],
                                 max_nfev=config.max_evaluations, ftol=1e-9, xtol=1e-9, gtol=1e-9)
        if not solution.success:
            raise ValueError('profile point did not converge')
        return dict(rho=float(rho), theta=solution.x.tolist(), rss=float(2 * solution.cost),
                    at_parameter_bound=bool(np.any(solution.active_mask)))


def profile(model, protocol):
    low, high = protocol['rho_bounds_m2']
    nominal_rho = model.scale[2]
    search = np.unique(np.r_[np.linspace(low, high, protocol['rho_grid_points']), nominal_rho])
    fits = [model.fit(rho) for rho in search]
    best = min(fits, key=lambda item: item['rss'])
    nominal = next(fit for fit in fits if fit['rho'] == nominal_rho)
    compatible = [f['rho'] for f in fits if f['rss'] <= best['rss'] + protocol['profile_rss_delta']]
    singular = np.linalg.svd(model.jacobian(best['theta'], best['rho']) * model.scale, compute_uv=False)
    return dict(grid=fits, profiled=best, nominal=nominal, near_minimum_rho_grid=compatible,
                scaled_singular_values=singular.tolist())


def describe_group(group):
    return dict(cycle=group.cycle, source_support=group.original['windows'], endpoint=group.original['t'],
                packet_digest=group.original['latest_packet'], original_reason=group.original['reason'])


def held_result(group, nominal, candidates):
    fit = PooledFit(group.windows, nominal)
    out = describe_group(group)
    out['fits'] = {}
    for name, sample in candidates.items():
        rho = sample['rho']
        trained = fit.residual(sample['theta'], rho)
        result = fit.fit(rho)
        out['fits'][name] = dict(**result, frozen_train_theta=sample['theta'],
                                 frozen_residual_per_row=float(np.mean(trained**2)),
                                 refitted_residual_per_row=result['rss'] / len(trained))
    out['original_triple_theta'] = group.original.get('theta') if group.original['reason'] == 'updated' else None
    return out


def harmonic_response(yaw, steer, time, frequencies):
    phase = 2 * np.pi * np.outer(time, frequencies)
    model = np.column_stack([np.ones(len(time)), time - np.mean(time), np.cos(phase), np.sin(phase)])
    values, _, rank, _ = np.linalg.lstsq(model, np.column_stack([yaw, steer]), rcond=None)
    if rank != model.shape[1]:
        raise ValueError('harmonic measurement is rank deficient')
    size = len(frequencies)
    tones = values[2:2+size] - 1j * values[2+size:]
    if np.any(abs(tones[:, 1]) < 1e-3):
        raise ValueError('steering has insufficient amplitude at an authored frequency')
    return tones[:, 0] / tones[:, 1], abs(tones[:, 1])


def raw_frequency(folder, runtime, nominal, protocol, frequencies, candidates, evidence):
    ego = folder / 'datasets/ac07_load300/ac07_load300-ego.csv'
    if prior.link.sha(ego) != runtime['ego_sha256']:
        raise ValueError('raw drive file digest mismatch')
    raw = [r.sample for r in prior.read_inputs(ego, evidence.frame_id.session_id, evidence.coordinate_contract)]
    config = joint.CONFIG
    bins = []
    for cycle in protocol['test_cycles']:
        begin = tick(protocol['phase_origin_s'] + cycle * protocol['phase_period_s'])
        block = raw[begin:begin + tick(protocol['phase_period_s'])]
        t = np.array([item.raw.t for item in block])
        if len(block) != tick(protocol['phase_period_s']) or not np.allclose(t, np.arange(begin, begin+len(t)) * prior.PERIOD):
            raise ValueError('incomplete 100 Hz held-out cycle')
        for item in block:
            gyro, speed, steer = item.raw.ego.r, item.raw.ego.v, item.steering_wheel_angle
            now = item.raw.t
            if (not (gyro.valid and speed.valid and steer.valid) or gyro.source_t != now or steer.source_t != now
                    or not 0 <= now - speed.source_t <= config.source_max_age_s + 1e-9
                    or abs(gyro.value) > config.max_wheel_yaw_radps or speed.value < config.min_speed_mps
                    or abs(steer.value / nominal.steering_ratio) > config.max_road_steer_rad
                    or not evidence.sensors.valid_at(evidence.sensors.binding, now)):
                raise ValueError('raw data outside the admitted acquisition domain')
        yaw = [item.raw.ego.r.value for item in block]
        steer = [item.steering_wheel_angle.value / nominal.steering_ratio for item in block]
        speed = np.array([item.raw.ego.v.value for item in block])
        if np.ptp(speed) > config.max_speed_span_mps:
            raise ValueError('held-out speed not quasi-constant')
        measured, amplitude = harmonic_response(yaw, steer, t - t[0], frequencies)
        jw = 2j * np.pi * np.array(frequencies)
        for name, fitted in candidates.items():
            n = base.with_rho(nominal, fitted['rho'])
            a1, a0, b1, b0 = base.bicycle_coefficients(fitted['theta'], float(np.mean(speed)), n)
            predicted = (b1 * jw + b0) / (jw**2 + a1 * jw + a0)
            ratio = measured / predicted
            bins.append(dict(cycle=cycle, method=name, frequencies_hz=frequencies,
                             measured_gain=abs(measured).tolist(), measured_phase_deg=np.angle(measured, deg=True).tolist(),
                             steer_amplitude_deg=np.rad2deg(amplitude).tolist(),
                             measured_minus_predicted_gain_pct=(100 * (abs(ratio) - 1)).tolist(),
                             measured_minus_predicted_phase_deg=np.angle(ratio, deg=True).tolist()))
    return bins


def score_set(entries, truth, band):
    scores = {}
    for name in ('profiled', 'nominal', 'original_triple'):
        points = [entry['original_triple_theta'] if name == 'original_triple' else entry['fits'][name]['theta']
                  for entry in entries]
        available = [x for x in points if x is not None]
        error = 100 * (np.asarray(available) / truth - 1)
        scores[name] = dict(groups=len(entries), available=len(available),
                            joint_in_band=int(np.sum(np.max(abs(error), axis=1) <= band)) if len(error) else 0,
                            rmse_pct=np.sqrt(np.mean(error**2, axis=0)).tolist() if len(error) else None,
                            signed_error_pct=error.tolist())
        if name != 'original_triple':
            scores[name].update(mean_frozen_residual_per_row=float(np.mean(
                [x['fits'][name]['frozen_residual_per_row'] for x in entries])),
                mean_refitted_residual_per_row=float(np.mean(
                [x['fits'][name]['refitted_residual_per_row'] for x in entries])))
    return scores


def advancement(score):
    tests = []
    for row in score:
        if row['scope'] != 'unseen_phase':
            continue
        profiled, nominal = row['methods']['profiled'], row['methods']['nominal']
        if row['policy'] == 'fixed_iz':
            better = np.linalg.norm(profiled['rmse_pct']) < np.linalg.norm(nominal['rmse_pct'])
            passed = bool(better and profiled['joint_in_band'] == profiled['groups'])
        else:
            passed = profiled['joint_in_band'] >= nominal['joint_in_band']
        tests.append(dict(seed=row['seed'], policy=row['policy'], pass_check=passed))
    return dict(pass_transfer=all(t['pass_check'] for t in tests), tests=tests)


def main(output):
    output.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    protocol = prior.read_json(HERE / 'protocol.json')
    capture = (HERE / protocol['capture']).resolve()
    schedule = (HERE / protocol['schedule_protocol']).resolve()
    frequencies = prior.read_json(schedule)['maneuvers']['multisine']['frequency_hz']
    runs, sampled, models, evidence, response = [], {}, {}, {}, []
    input_paths = [Path(__file__), HERE / 'protocol.json', schedule, JOINT / 'run_study.py',
                   joint.BASIS / 'study.py', prior.RESEARCH / 'vde/yaw_integral_m6.py']
    for seed in (protocol['train_seed'], protocol['test_seed']):
        for policy in protocol['plant_policies']:
            folder = capture / f'seed-{seed}' / policy
            runs.append((seed, policy, folder))
            input_paths.extend(folder / path for path in ('source/trace.csv', 'source/runtime.json',
                'source/packets.jsonl.gz', 'source/integral-fits.jsonl.gz', 'joint/groups.jsonl.gz',
                'joint/trace.csv', 'joint/frozen-traces.json', 'datasets/ac07_load300/ac07_load300-ego.csv'))
    digests = {str(path): prior.link.sha(path) for path in input_paths}
    prior.write_json(output / 'frozen.json', dict(protocol=protocol, file_hashes=digests))
    with prior.estimation_guard():
        for seed, policy, folder in runs:
            print(f'Validate original M5 window groups {seed} {policy}', flush=True)
            n, scopes, runtime = load_groups(folder, seed, protocol)
            sampled[seed, policy] = scopes
            evidence[seed, policy] = n, runtime
        for policy in protocol['plant_policies']:
            key = protocol['train_seed'], policy
            groups = sampled[key]['train']
            model = PooledFit([w for g in groups for w in g.windows], evidence[key][0])
            fits = profile(model, protocol)
            fits['train_groups'] = [describe_group(g) for g in groups]
            models[policy] = fits
        comparisons = []
        for seed, policy, _ in runs:
            n, _ = evidence[seed, policy]
            candidates = {name: models[policy][name] for name in ('profiled', 'nominal')}
            for scope, groups in sampled[seed, policy].items():
                entries = [held_result(g, n, candidates) for g in groups]
                comparisons.append(dict(seed=seed, policy=policy, scope=scope, groups=entries))
        prior.write_json(output / 'blind-fits.json', dict(profiles=models, comparisons=comparisons))
    blind_digest = prior.link.sha(output / 'blind-fits.json')

    archived = prior.read_json(capture / 'summary.json')['fresh']
    targets = {(r['seed'], r['policy']): r['event'] for r in archived}
    scores = []
    for result in comparisons:
        target = targets[result['seed'], result['policy']]
        assert all(w[0] >= target['t'] for g in result['groups'] for w in g['source_support'])
        methods = score_set(result['groups'], np.array(target['after'][:2]), protocol['ratio_band_pct'])
        scores.append(dict(seed=result['seed'], policy=result['policy'], scope=result['scope'],
                           rho_reference_m2=target['rho_plant_after'], methods=methods))
    decision = advancement(scores)
    if not decision['pass_transfer']:
        with prior.estimation_guard():
            for seed, policy, folder in runs:
                n, runtime = evidence[seed, policy]
                candidates = {name: models[policy][name] for name in ('profiled', 'nominal')}
                item = sampled[seed, policy]['unseen_phase'][0].windows[0].input_evidence
                bins = raw_frequency(folder, runtime, n, protocol, frequencies, candidates, item)
                response.append(dict(seed=seed, policy=policy, cycles=bins))
        prior.write_json(output / 'frequency-response.json', response)
    assert prior.link.sha(output / 'blind-fits.json') == blind_digest
    assert all(prior.link.sha(Path(path)) == digest for path, digest in digests.items())
    assert snapshot == paired.workspace_snapshot()
    prior.write_json(output / 'summary.json', dict(scoring=scores, advancement=decision,
        frequency_diagnostic_ran=bool(response), blind_fit_sha256=blind_digest,
        diagnostic_updates=0, ui_M6_locked=True, M3_feedback=False))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    main(parser.parse_args().output.resolve())
