"""Causal confirmation of a nominal update on a later original 100 Hz window."""

from dataclasses import dataclass
import csv
import gzip
import json

import numpy as np

from capture_new import joint, prior, previous_learner


@dataclass(frozen=True)
class Proposal:
    estimate: dict
    support: object
    t: float
    endpoint: str


def estimate_from_row(row):
    sigma = row['causal_sigma_rho']
    return dict(theta=[float(row['causal_Cf_m']), float(row['causal_Cr_m'])],
                covariance=json.loads(row['causal_covariance']), rho=float(row['causal_rho']),
                sigma_rho=float(sigma) if sigma else None)


def is_independent(pending, witness):
    return (witness.binding == pending.support.binding and witness.start > pending.t
            and not (witness.source_keys & pending.support.source_keys))


def evaluate(proposal, window, nominal, protocol):
    anchor = np.array([nominal.cf_n_per_rad, nominal.cr_n_per_rad]) / nominal.mass_kg
    fit = joint.stable_fit((window,), nominal, anchor)
    if fit['reason'] != 'updated':
        return 'ambiguous_confirmation', dict(witness_status=fit['reason'])
    theta = proposal.estimate['theta']
    residual = joint.integral_residual(theta, window, nominal, joint.WEIGHTS)
    noise, _ = joint.integral_covariance(theta, window, nominal, joint.WEIGHTS)
    whitened = np.linalg.solve(np.linalg.cholesky(noise), residual)
    rss = float(whitened @ whitened / 2)
    gap = abs(100 * (fit['theta'][1] / theta[1] - 1))
    ok = rss <= joint.CONFIG.max_normalized_residual and gap <= protocol['confirm_cr_relative_error_pct']
    return ('confirmed' if ok else 'contradicted'), dict(witness_Cr_m=fit['theta'][1],
                relative_Cr_gap_pct=gap, normalized_pending_residual=rss)


class ConfirmNominal:
    def __init__(self, mode, initial, protocol):
        self.mode = mode
        self.state = initial
        self.anchor = initial.theta[1]
        self.pending = None
        self.protocol = protocol

    def step(self, t, authorized, candidate, witness, verify, model_change=None):
        details = []
        if self.pending is not None and t - self.pending.t > self.protocol['max_pending_age_s'] + 1e-9:
            details.append(dict(action='proposal_expired', proposal_t=self.pending.t))
            self.pending = None
        if not authorized:
            return 'hold:m5_not_authorized', details
        if witness is not None:
            assert witness.end == t
        if model_change is not None:
            update, support = model_change
            self.state = previous_learner.take(self.state, update, support)
            self.anchor = self.state.theta[1]
            self.pending = None
            return 'causal_model_update', details
        status = 'hold:no_nominal_proposal'
        if witness is not None and self.pending is not None:
            if witness.binding != self.pending.support.binding:
                details.append(dict(action='proposal_binding_invalid', proposal_t=self.pending.t))
                self.pending = None
                status = 'hold:proposal_binding_invalid'
            elif is_independent(self.pending, witness):
                pending = self.pending
                result, diagnostic = verify(pending, witness.windows[0])
                details.append(dict(action=result, proposal_t=pending.t, proposal_source=pending.support.start,
                                    proposal_packet=pending.endpoint, witness_start=witness.start,
                                    witness_packet=witness.windows[0].packet_digests[-1], **diagnostic))
                if result == 'confirmed':
                    self.state = previous_learner.take(self.state, pending.estimate, pending.support.start)
                    self.anchor = self.state.theta[1]
                    self.pending = None
                    return 'nominal_confirmed', details
                if result == 'contradicted':
                    self.pending = None
                    status = 'hold:nominal_contradicted'
                else:
                    status = 'hold:ambiguous_confirmation'
            else:
                status = 'hold:wait_disjoint_samples'
        if candidate is not None:
            assert candidate.t == t and candidate.support.end == t
            small = abs(100 * (candidate.estimate['theta'][1] / self.anchor - 1)) <= self.protocol['significant_cr_shift_pct']
            if self.mode == 'selective' and small:
                self.state = previous_learner.take(self.state, candidate.estimate, candidate.support.start)
                return 'nominal_small_shift', details
            if self.pending is None:
                self.pending = candidate
                details.append(dict(action='proposal_recorded', proposal_t=t, proposal_source=candidate.support.start,
                                    proposal_packet=candidate.endpoint))
                return 'hold:proposal_pending', details
        if self.pending is not None and status == 'hold:no_nominal_proposal':
            status = 'hold:proposal_pending'
        return status, details


def read_decisions(path):
    with gzip.open(path, 'rt', encoding='utf-8') as f:
        return list(map(json.loads, f))


def replay(source, baseline, causal, output, protocol):
    output.mkdir(parents=True)
    with prior.estimation_guard():
        inherited = prior.read_json(causal / 'sealed.json')
        trace = causal / 'trace.csv'
        assert inherited['trace'] == prior.link.sha(trace)
        assert inherited['baseline'] == prior.link.sha(baseline / 'trace.csv')
        assert inherited['decisions'] == prior.link.sha(causal / 'decisions.jsonl.gz')
        rows = prior.table(trace)
        runtime = prior.read_json(source / 'runtime.json')
        assert runtime['trace_sha256'] == prior.link.sha(source / 'trace.csv')
        n = prior.NominalVehicleParameters(**runtime['nominal'])
        rho = n.inertia_kgm2 / n.mass_kg
        initial = runtime['initial']['integral']
        initial_state = previous_learner.Estimate(tuple(initial['theta']), tuple(map(tuple, initial['covariance'])), rho)
        learners = {mode: ConfirmNominal(mode, initial_state, protocol) for mode in protocol['methods']}
        _, fits = joint.load_group_trace(baseline)
        triples = {x['t']: x for x in fits if x['method'] == 'triple'}
        windows = joint.base.read_fits(source)
        specifications = {x['window']['end_t']: x['window'] for x in windows}
        assert len(specifications) == len(windows)
        raw = joint.base.load_sources(source, windows, rows)
        validated = {}

        def get_window(time):
            if time not in validated:
                validated[time] = joint.base.validate_window(specifications[time], raw, n)
            return validated[time]

        with (
            (output / 'trace.csv').open('x', encoding='utf-8', newline='') as f,
            gzip.open(output / 'confirmation.jsonl.gz', 'xt', encoding='utf-8') as audit,
        ):
            writer = None
            for row in rows:
                t = float(row['t'])
                authorized = row['gate_open'] == row['state_qualified'] == row['upstream_M6_locked'] == 'True'
                witness, proposal, core = None, None, None
                if t in specifications:
                    assert authorized and row['m3_parameter_version'] == '0'
                    witness = previous_learner.Group.build([get_window(t)])
                if row['causal_updated'] == 'True':
                    assert authorized
                    estimate = estimate_from_row(row)
                    if row['causal_reason'] == 'nominal_triple':
                        original = triples[t]
                        assert all(end <= t for _, end in original['windows'])
                        support = previous_learner.Group.build([get_window(end) for _, end in original['windows']])
                        assert support.end == t and support.windows[-1].packet_digests[-1] == original['latest_packet']
                        proposal = Proposal(estimate, support, t, original['latest_packet'])
                    else:
                        assert row['causal_reason'] in ('alternate_inertia', 'evidence_supports_nominal')
                        core = estimate, float(row['causal_support_begin'])
                for name, learner in learners.items():
                    previous = learner.state
                    status, details = learner.step(t, authorized, proposal, witness,
                        lambda pending, raw_window: evaluate(pending, raw_window, n, protocol), core)
                    if learner.state is not previous:
                        assert authorized and learner.state.support_begin <= t
                    for record in details:
                        audit.write(json.dumps(dict(mode=name, t=t, **record), allow_nan=False) + '\n')
                    previous_learner.add(row, name, learner.state, previous, status, n)
                    row[name+'_pending_at'] = None if learner.pending is None else learner.pending.t
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
        prior.write_json(output / 'sealed.json', dict(trace=prior.link.sha(output/'trace.csv'),
                decisions=prior.link.sha(output/'confirmation.jsonl.gz'), causal_source=inherited['trace']))
