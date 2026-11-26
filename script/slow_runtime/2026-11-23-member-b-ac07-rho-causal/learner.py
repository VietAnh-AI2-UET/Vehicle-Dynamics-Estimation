"""Isolated, causal inertia trial. Only completed original M5 groups reach the fit."""

from collections import deque
from dataclasses import dataclass
import csv
import gzip
import json

import numpy as np
from scipy.optimize import least_squares

from capture import joint, prior


@dataclass(frozen=True)
class Group:
    windows: tuple
    source_keys: frozenset
    binding: tuple

    @classmethod
    def build(cls, windows):
        first = windows[0].input_evidence
        keys = {('gyro_steer', t) for w in windows for t in w.source_times}
        keys |= {('speed', t) for w in windows for t in w.speed_source_times}
        binding = (first.sensors, first.m3_epoch, first.clock_id, first.frame_id.session_id,
                   first.frame_id.sensor_epoch, first.steering_sigma_rad, first.rho_relative_sigma)
        return cls(tuple(windows), frozenset(keys), binding)

    @property
    def start(self):
        return min(stamp for _, stamp in self.source_keys)

    @property
    def end(self):
        return self.windows[-1].end_t


def choose_groups(history, protocol):
    tail = history[-1]
    groups, supports = [tail], set(tail.source_keys)
    speeds = [w.mean_speed for w in tail.windows]
    for previous in reversed(tuple(history)[:-1]):
        if tail.end - previous.start > protocol['history_s'] + 1e-9:
            continue
        previous_speeds = [w.mean_speed for w in previous.windows]
        if (previous.binding == tail.binding and previous.end < groups[-1].start
                and not (supports & previous.source_keys)
                and np.ptp(speeds + previous_speeds) <= protocol['max_mean_speed_span_mps']):
            groups.append(previous)
            supports.update(previous.source_keys)
            speeds.extend(previous_speeds)
        if len(groups) == protocol['groups_per_fit']:
            return groups[::-1]
    return None


class CompactModel:
    """Cache the five linear projections of each window before scanning rho."""

    def __init__(self, nominal, blocks):
        self.scale = np.array([nominal.cf_n_per_rad / nominal.mass_kg,
                               nominal.cr_n_per_rad / nominal.mass_kg,
                               nominal.inertia_kgm2 / nominal.mass_kg])
        self.lf, self.lr = nominal.lf_m, nominal.lr_m
        self.w = np.array([b[0] for b in blocks])
        self.speed = np.array([b[1] for b in blocks])[:, None]

    @staticmethod
    def block(window, nominal):
        a, b, c = joint.WEIGHTS
        ratio = np.array([nominal.cf_n_per_rad, nominal.cr_n_per_rad]) / nominal.mass_kg
        _, (raw, speed, _) = joint.integral_covariance(ratio, window, nominal, joint.WEIGHTS)
        chol = np.linalg.cholesky(2 * (np.asarray(raw) + np.asarray(speed)))
        projections = np.stack([c @ window.yaw, b @ window.yaw, a @ window.yaw,
                                -b @ window.steer, -a @ window.steer])
        return np.linalg.solve(chol, projections.T).T, window.mean_speed

    def coefficients(self, theta, rho):
        cf, cr = theta
        lf, lr, v = self.lf, self.lr, self.speed
        length = lf + lr
        a1 = (cf + cr + (lf**2 * cf + lr**2 * cr) / rho) / v
        a0 = cf * cr * length**2 / (rho*v*v) + (lr*cr-lf*cf) / rho
        return a1, a0, lf*cf/rho, cf*cr*length/(rho*v)

    def residual(self, theta, rho):
        a1, a0, b1, b0 = self.coefficients(theta, rho)
        r2, r1, r0, d1, d0 = self.w.transpose(1, 0, 2)
        return (r2 + a1*r1 + a0*r0 + b1*d1 + b0*d0).ravel()

    def jacobian(self, theta, rho, with_rho=False):
        cf, cr = theta
        lf, lr, v = self.lf, self.lr, self.speed
        length = lf + lr
        _, r1, r0, d1, d0 = self.w.transpose(1, 0, 2)
        cf_col = (1 + lf**2/rho)/v*r1 + (cr*length**2/(rho*v*v)-lf/rho)*r0 + lf/rho*d1 + cr*length/(rho*v)*d0
        cr_col = (1 + lr**2/rho)/v*r1 + (cf*length**2/(rho*v*v)+lr/rho)*r0 + cf*length/(rho*v)*d0
        columns = [cf_col.ravel(), cr_col.ravel()]
        if with_rho:
            _, a0, b1, b0 = self.coefficients(theta, rho)
            col = -(lf**2*cf + lr**2*cr)/(rho*rho*v)*r1 - (a0*r0 + b1*d1 + b0*d0)/rho
            columns.append(col.ravel())
        return np.column_stack(columns)

    def fit(self, rho):
        cfg = joint.CONFIG
        fit = least_squares(self.residual, self.scale[:2], jac=self.jacobian, args=(rho,),
                            bounds=(cfg.lower_ratio, cfg.upper_ratio), x_scale=self.scale[:2],
                            max_nfev=cfg.max_evaluations, ftol=1e-9, xtol=1e-9, gtol=1e-9)
        if not fit.success:
            raise ValueError('optimization at an inertia point did not converge')
        return dict(rho=float(rho), theta=fit.x.tolist(), rss=float(2*fit.cost),
                    bound=bool(np.any(fit.active_mask)))


def qualified_fit(fit, models, config, with_rho):
    pooled, subgroups = models
    rho, theta = fit['rho'], fit['theta']
    jac = pooled.jacobian(theta, rho, with_rho)
    scaled = np.linalg.svd(jac * pooled.scale[:jac.shape[1]], compute_uv=False)
    if fit['bound']:
        return None, 'stiffness_bound'
    if scaled[-1] < joint.CONFIG.min_relative_singular or scaled[-1]/scaled[0] < joint.CONFIG.min_singular_ratio:
        return None, 'weak_information'
    if fit['rss'] / (len(jac) - jac.shape[1]) > config['max_normalized_subgroup_rss']:
        return None, 'pooled_residual'
    subgroup_parameters = []
    for model in subgroups:
        residual = model.residual(theta, rho)
        if (residual @ residual) / (len(residual) - 2) > config['max_normalized_subgroup_rss']:
            return None, 'subgroup_residual'
        local = model.fit(rho)
        if local['bound']:
            return None, 'subgroup_stiffness_bound'
        subgroup_parameters.append(local['theta'])
    spread = 100 * np.ptp(subgroup_parameters, axis=0) / theta
    if max(spread) > config['max_group_ratio_spread_pct']:
        return None, 'subgroup_disagreement'
    covariance = np.linalg.inv(jac.T @ jac)
    covariance = (covariance + covariance.T) / 2
    if not np.isfinite(covariance).all() or np.linalg.eigvalsh(covariance).min() <= 0:
        raise ValueError('invalid local covariance')
    return dict(**fit, covariance=covariance[:2, :2].tolist(),
                sigma_rho=float(covariance[2, 2]**.5) if with_rho else None,
                subgroup_spread_pct=spread.tolist(), singular=scaled.tolist()), 'qualified'


def assess(groups, blocks, nominal, protocol):
    subsets = [[blocks[w.end_t] for w in group.windows] for group in groups]
    model = CompactModel(nominal, [b for subset in subsets for b in subset])
    models = model, [CompactModel(nominal, subset) for subset in subsets]
    low, high = protocol['rho_bounds_m2']
    anchor = model.scale[2]
    grid = np.unique(np.r_[np.linspace(low, high, protocol['rho_grid_points']), anchor])
    fits = [model.fit(rho) for rho in grid]
    best = min(fits, key=lambda fit: fit['rss'])
    nominal = next(fit for fit in fits if fit['rho'] == anchor)
    compatible = [fit['rho'] for fit in fits if fit['rss'] <= best['rss'] + protocol['profile_rss_delta']]
    gain = 1 - best['rss'] / max(nominal['rss'], np.finfo(float).tiny)
    narrow = (low < compatible[0] <= compatible[-1] < high
              and compatible[-1]-compatible[0] <= protocol['max_rho_profile_width_m2'])
    decision, why = None, 'broad_or_bounded_rho_profile'
    if narrow:
        if abs(best['rho'] - anchor) >= protocol['min_rho_shift_m2'] and gain >= protocol['min_nominal_rss_gain_fraction']:
            decision, why = qualified_fit(best, models, protocol, with_rho=True)
            if decision is not None:
                why = 'alternate_inertia'
        elif anchor in compatible and abs(best['rho'] - anchor) < protocol['min_rho_shift_m2']:
            decision, why = qualified_fit(nominal, models, protocol, with_rho=False)
            if decision is not None:
                why = 'evidence_supports_nominal'
        else:
            why = 'weak_rho_shift_over_nominal'
    fixed, fixed_why = qualified_fit(nominal, models, protocol, with_rho=False)
    debug = dict(best=best, nominal=nominal, compatible=compatible, gain=float(gain),
                 group_support=[[g.start, g.end] for g in groups], status=why, pooled_status=fixed_why)
    return decision, fixed, debug


def same_nominal_update(row, rho):
    if row['triple_updated'] != 'True':
        return None
    return dict(theta=[float(row['triple_Cf_m']), float(row['triple_Cr_m'])],
                covariance=json.loads(row['triple_covariance']), rho=float(rho), sigma_rho=None)


@dataclass(frozen=True)
class Estimate:
    theta: tuple
    covariance: tuple
    rho: float
    sigma_rho: float | None = None
    updates: int = 0
    support_begin: float | None = None


def take(old, result, first_source):
    return Estimate(tuple(result['theta']), tuple(map(tuple, result['covariance'])), result['rho'],
                    result['sigma_rho'], old.updates + 1, first_source)


def transition(old, candidate, nominal_update, nominal_rho, pool_start, nominal_start, why):
    if candidate is not None and (candidate['rho'] != nominal_rho or old.rho != nominal_rho):
        return take(old, candidate, pool_start), why
    if old.rho == nominal_rho and nominal_update is not None:
        return take(old, nominal_update, nominal_start), 'nominal_triple'
    return old, 'hold:' + why


def add(row, method, state, previous, reason, nominal):
    cf, cr = state.theta
    row.update({f'{method}_{key}': value for key, value in dict(
        Cf_m=cf, Cr_m=cr, K_us=(nominal.lr_m/cf-nominal.lf_m/cr)/(nominal.lf_m+nominal.lr_m),
        updated=state.updates != previous.updates, updates=state.updates, reason=reason,
        covariance=json.dumps(state.covariance), sigma_cf=state.covariance[0][0]**.5,
        sigma_cr=state.covariance[1][1]**.5, support_begin=state.support_begin,
        rho=state.rho, sigma_rho=state.sigma_rho).items()})


def replay(source, baseline, output, protocol):
    output.mkdir(parents=True)
    with prior.estimation_guard():
        rows, candidates = joint.load_group_trace(baseline)
        runtime = prior.read_json(source / 'runtime.json')
        raw_trace = source / 'trace.csv'
        assert prior.link.sha(raw_trace) == runtime['trace_sha256']
        nominal = prior.NominalVehicleParameters(**runtime['nominal'])
        rho = nominal.inertia_kgm2 / nominal.mass_kg
        triples = {record['t']: record for record in candidates if record['method'] == 'triple'}
        ends = {end for triple in triples.values() for _, end in triple['windows']}
        attempts = [r for r in joint.base.read_fits(source) if r['window']['end_t'] in ends]
        raw = joint.base.load_sources(source, attempts, rows)
        original_windows = {r['window']['end_t']: r['window'] for r in attempts}

        history, windows, blocks = deque(), {}, {}
        initial = runtime['initial']['integral']
        causal = pooled = Estimate(tuple(initial['theta']), tuple(map(tuple, initial['covariance'])), rho)
        with (
            (output / 'trace.csv').open('x', encoding='utf-8', newline='') as f,
            gzip.open(output / 'decisions.jsonl.gz', 'xt', encoding='utf-8') as details,
        ):
            writer = None
            for row in rows:
                t = float(row['t'])
                before_ca, before_po = causal, pooled
                why_ca = why_po = 'hold:' + row['triple_reason']
                current = triples.get(t)
                if current is not None:
                    assert row['gate_open'] == row['state_qualified'] == row['upstream_M6_locked'] == 'True'
                    assert row['m3_parameter_version'] == '0' and current['windows'][-1][1] == t
                    selected = []
                    for start, end in current['windows']:
                        assert end <= t
                        if end not in windows:
                            windows[end] = joint.base.validate_window(original_windows[end], raw, nominal)
                            blocks[end] = CompactModel.block(windows[end], nominal)
                        assert windows[end].start_t == start
                        selected.append(windows[end])
                    assert selected[-1].packet_digests[-1] == current['latest_packet']
                    assert t - selected[0].start_t <= 8 + 1e-9
                    assert all(joint.compatible(a, b, {'group_speed_span_mps': .5})
                               for i, a in enumerate(selected) for b in selected[i+1:])
                    history.append(Group.build(selected))
                    while history and t - history[0].end > protocol['history_s']:
                        history.popleft()
                    group = choose_groups(history, protocol)
                    decision, fixed = None, None
                    why = 'insufficient_distinct_groups'
                    support_start = None
                    debug = dict(status=why)
                    if group:
                        support_start = group[0].start
                        assert t - support_start <= protocol['history_s'] + 1e-9
                        try:
                            decision, fixed, debug = assess(group, blocks, nominal, protocol)
                            why = debug['status']
                        except (ValueError, FloatingPointError, np.linalg.LinAlgError):
                            why = 'profile_numeric_failure'
                            debug = dict(status=why, group_support=[[g.start, g.end] for g in group])
                    nominal_step = same_nominal_update(row, rho)
                    nominal_start = float(row['triple_support_begin']) if nominal_step else None
                    causal, why_ca = transition(causal, decision, nominal_step, rho, support_start, nominal_start, why)
                    if fixed is not None:
                        pooled, why_po = take(pooled, fixed, support_start), 'fixed_inertia_pool'
                    elif nominal_step is not None:
                        pooled, why_po = take(pooled, nominal_step, nominal_start), 'nominal_triple'
                    else:
                        why_po = 'hold:' + debug.get('pooled_status', why)
                    details.write(json.dumps(dict(t=t, endpoint=current['latest_packet'], candidate=decision, fixed=fixed,
                        causal_reason=why_ca, pooled_reason=why_po, **debug), allow_nan=False) + '\n')
                for name, state, before, reason in (('causal', causal, before_ca, why_ca), ('pooled', pooled, before_po, why_po)):
                    if state is not before:
                        assert row['gate_open'] == 'True' and state.support_begin <= t
                    add(row, name, state, before, reason, nominal)
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
        prior.write_json(output / 'sealed.json', dict(
            trace=prior.link.sha(output / 'trace.csv'), decisions=prior.link.sha(output / 'decisions.jsonl.gz'),
            baseline=prior.link.sha(baseline / 'trace.csv')))
