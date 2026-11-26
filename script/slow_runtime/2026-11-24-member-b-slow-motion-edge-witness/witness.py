"""Qualify a padding-only edge using one adjacent observation-model fit."""

from dataclasses import replace
import hashlib
import math
from unittest.mock import patch

from capture_witness import prior
from fit_region import fit
from grid_analysis import audit_nominal, edge_cause, profile_stats
from guarded_motion import evidence as original_evidence
from profile_region import node, scanned_region
from run_profile import causal
from track import encode


def witness_status(point, original_loss, cutoff):
    candidate = point.get('loss')
    if point['reason'] != 'fit' or candidate is None or not math.isfinite(candidate):
        return 'outside_fit_unavailable', None
    excess = candidate-original_loss
    if excess <= cutoff:
        return 'outside_compatible', excess
    return 'outside_excluded', excess


def examine(info, low, high, step, solve, cutoff):
    sides = edge_cause(info, low, high)
    assert sides
    if any(cause != 'padding_only' for cause in sides.values()):
        return dict(status='original_edge_compatible', sides=sides, outside={})
    outside = {}
    for side in sides:
        rho = round(low-step if side == 'lower' else high+step, 10)
        point = solve(rho)
        status, excess = witness_status(point, info['best_loss'], cutoff)
        outside[side] = dict(status=status, excess_loss=excess, rho_m2=rho, fit_reason=point['reason'])
    clear = all(item['status'] == 'outside_excluded' for item in outside.values())
    return dict(status='padding_cleared' if clear else 'outside_not_excluded', sides=sides, outside=outside)


def digest(region):
    return hashlib.sha256(encode(region).encode()).hexdigest()


def build(source, output, experiment, calibration, guard):
    output.mkdir(parents=True)
    with prior.estimation_guard():
        prior.write_json(output/'capture-seal.json', prior.read_json(source/'capture-seal.json'))
        _, recorded = causal.load_fit(source)
        entries = iter(recorded)
        profile = experiment['profile']
        low, high, step = (profile[k] for k in ('rho_min_m2', 'rho_max_m2', 'rho_step_m2'))
        proofs = {}

        def observe(window, nominal, dt, measurement):
            entry = next(entries)
            audit_nominal(entry, window, nominal, dt, measurement)
            info = profile_stats(entry, calibration, experiment, nominal, guard)
            if info.get('guard') == 'grid_edge':
                region = scanned_region(entry, calibration, experiment, nominal)

                def at(rho):
                    vehicle = replace(nominal, inertia_kgm2=rho*nominal.mass_kg)
                    return node(fit(window, vehicle, dt, measurement), rho, measurement)

                proof = examine(info, low, high, step, at, calibration['loss_cutoff'])
                proofs[str(entry['tick'])] = dict(proof, region_sha256=digest(region),
                    packet_sha256=entry['packet_sha256'], support=entry['support'], original_best=info['best_rho_m2'],
                    original_best_loss=info['best_loss'], original_gate_nominal=region['excess_loss_at_nominal'])
            return dict(reason=entry['reason'])

        settings = {k: experiment[k] for k in ('fit','tilt_sensor','static_bias')}
        with patch.object(causal, 'fit', observe):
            causal.replay(output, settings)
        _, matched = causal.load_fit(output)
        assert next(entries, None) is None
        assert all(all(a[k] == b[k] for k in ('tick','support','packet_sha256'))
                   for a, b in zip(recorded, matched, strict=True))
        result = output/'edge-proof.json'
        prior.write_json(result, dict(original_bounds_m2=[low, high], step_m2=step,
                                       cutoff=calibration['loss_cutoff'], proofs=proofs))
    files = (result, output/'blind-summary.json', output/'blind-fits.jsonl.gz', source/'blind-fits.jsonl.gz')
    return proofs, {str(p): prior.link.sha(p) for p in files}


class OfferClassifier:
    def __init__(self, frames, proofs):
        self.cleared = {}
        unbound = set(proofs)
        for i, row in enumerate(frames):
            key = str(i)
            if key not in proofs:
                continue
            proof = proofs[key]
            offer = row['offer']
            assert proof['support'] == offer['support'] and proof['packet_sha256'] == row['sha']
            assert digest(offer['region']) == proof['region_sha256']
            assert row['gate'] and tuple(proof['support']['clock_epoch_identity']) == offer['value'].identity
            if proof['status'] == 'padding_cleared':
                self.cleared[id(offer['region'])] = offer['region']
            unbound.remove(key)
        assert not unbound

    def classify(self, region, loss_cutoff, max_span):
        kind = original_evidence(region, loss_cutoff, max_span)
        if kind == 'grid_edge' and self.cleared.get(id(region)) is region:
            # Only the edge condition is discharged. Retain the original span
            # and nominal checks and pass the original region to the receipt.
            classification = dict(region, grid_min_m2=-math.inf, grid_max_m2=math.inf)
            return original_evidence(classification, loss_cutoff, max_span)
        return kind

    def kind(self, offer, guard, calibration):
        return self.classify(offer['region'], calibration['loss_cutoff'], guard['max_profile_span_m2'])
