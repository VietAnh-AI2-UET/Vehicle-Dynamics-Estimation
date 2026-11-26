"""Track the frozen scan in an isolated M6 replay."""

from collections import Counter
import csv
from dataclasses import dataclass
import gzip
import hashlib
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from capture_m6 import prior
from fit_region import understeer
import profile_region
import run_profile


@dataclass(frozen=True)
class Estimate:
    theta: tuple
    ku: float
    equivalent_scale: tuple
    conditional_covariance: tuple
    updates: int = 0
    accepted_tick: int | None = None
    region_id: str = ''
    oldest_tick: int | None = None
    ku_narrow: bool | None = None


def initial_state(nominal, baseline):
    cf, cr = baseline['theta']
    covariance = tuple(map(tuple, baseline['covariance']))
    sigma = tuple(covariance[i][i]**.5 for i in range(2))
    return Estimate((cf,cr),float(understeer([cf,cr],nominal)),sigma,covariance)


def scan_fits(folder, experiment):
    ordinary_node = profile_region.node

    def node_with_covariance(result, rho, measurement):
        node = ordinary_node(result,rho,measurement)
        if result['reason']=='fit':
            node['covariance'] = result['covariance']
        return node

    with patch.object(profile_region,'node',node_with_covariance):
        run_profile.replay(folder,experiment)


def encode(payload):
    return json.dumps(payload, allow_nan=False, sort_keys=True, separators=(',',':'))


def decide(state, row, proposal, calib, experiment, nominal):
    stamp = run_profile.causal.tick(float(row['t']))
    if row['gate_open']!='True':
        assert proposal is None
        return state, 'gate_closed', None
    if proposal is None:
        return state, 'no_fresh_fit', None
    support = proposal['support']
    identity = support['clock_epoch_identity']
    assert proposal['tick']==stamp and proposal['packet_sha256']==row['packet_sha256']
    assert row['upstream_M6_locked']=='True' and row['m3_parameter_version']=='0'
    assert support['gate_expiry']==float(row['valid_until_t']) >= float(row['t'])
    assert identity[2]==int(row['m3_epoch']) and identity[3]==row['clock_id']
    assert support['earliest_dynamic_source_tick'] <= support['window_start_tick'] <= stamp
    assert support['newest_tilt'] <= support['newest_tilt_arrival'] <= stamp <= support['newest_tilt_expiry']
    region = profile_region.scanned_region(proposal,calib,experiment,nominal)
    if region['reason']!='region':
        return state, region['reason'], None
    if not region['narrow']:
        return state, 'wide_region', None

    best_node = next(n for n in proposal['nodes'] if n['rho_m2']==region['best_rho_m2'])
    conditional = np.asarray(best_node['covariance'])
    assert np.isfinite(conditional).all() and np.allclose(conditional,conditional.T,rtol=0,atol=1e-10)
    assert np.linalg.eigvalsh(conditional).min()>0
    center = np.asarray(region['value'])
    low, high = map(np.asarray,region['bounds'])
    scale = tuple(np.maximum(center-low,high-center)/calib['stiffness_multiplier'])
    payload = dict(sequence=state.updates+1, tick=stamp, packet_sha256=proposal['packet_sha256'],
                   support=support, region=region, equivalent_scale=scale, conditional_covariance=conditional.tolist())
    digest = hashlib.sha256(encode(payload).encode('utf-8')).hexdigest()
    accepted = Estimate(tuple(center),region['ku'],scale,tuple(map(tuple,conditional.tolist())),state.updates+1,
                        stamp,digest,support['earliest_dynamic_source_tick'],region['ku_narrow'])
    return accepted,'updated',dict(id=digest,**payload)


def seconds(stamp):
    return round(stamp*prior.PERIOD,8) if stamp is not None else ''


def trace_row(time, ordinal, row, state, reason):
    return dict(t=time, gate_open=row['gate_open'], gate_reason=row['gate_reason'],
        profile_Cf_m=state.theta[0], profile_Cr_m=state.theta[1], profile_K_us=state.ku,
        profile_sigma_cf=state.equivalent_scale[0], profile_sigma_cr=state.equivalent_scale[1],
        profile_conditional_sigma_cf=state.conditional_covariance[0][0]**.5,
        profile_conditional_sigma_cr=state.conditional_covariance[1][1]**.5,
        profile_covariance=encode(state.conditional_covariance), profile_updates=state.updates,
        profile_updated=reason=='updated', profile_reason=reason, profile_region_id=state.region_id,
        profile_support_begin=seconds(state.oldest_tick), profile_support_end=seconds(state.accepted_tick),
        profile_region_age_s=seconds(ordinal-state.accepted_tick) if state.accepted_tick is not None else '',
        profile_ku_narrow=state.ku_narrow, packet_sha256=row['packet_sha256'])


def replay(folder, calibration, experiment):
    scan_fits(folder,experiment)
    blind, entries = run_profile.causal.load_fit(folder)
    proposals = {e['tick']:e for e in entries}
    assert len(proposals)==len(entries)
    seal = prior.read_json(folder/'capture-seal.json')
    source = Path(seal['source'])
    assert prior.link.sha(source/'trace.csv')==seal['files'][str(source/'trace.csv')]
    output = folder/'m6-isolated'
    output.mkdir()
    reasons = Counter()
    with prior.estimation_guard():
        runtime = prior.read_json(source/'runtime.json')
        nominal = prior.NominalVehicleParameters(**runtime['nominal'])
        state = initial_state(nominal,runtime['initial']['integral'])
        with ((source/'trace.csv').open(encoding='utf-8',newline='') as original,
              (output/'trace.csv').open('x',encoding='utf-8',newline='') as traces,
              gzip.open(output/'updates.jsonl.gz','xt',encoding='utf-8',compresslevel=3) as updates):
            writer = None
            for i,row in enumerate(csv.DictReader(original)):
                t = float(row['t'])
                assert run_profile.causal.tick(t)==i
                before = state
                state, reason, payload = decide(state,row,proposals.get(i),calibration,experiment,nominal)
                reasons[reason] += 1
                if payload:
                    assert row['gate_open']=='True' and state.updates==before.updates+1
                    updates.write(encode(payload)+'\n')
                else:
                    assert state is before
                out = trace_row(t,i,row,state,reason)
                if writer is None:
                    writer = csv.DictWriter(traces,fieldnames=list(out))
                    writer.writeheader()
                writer.writerow(out)
    assert sum(reasons.values())==seal['frames']
    paths = (output/'trace.csv',output/'updates.jsonl.gz',folder/'blind-summary.json')
    prior.write_json(output/'sealed.json',dict(hashes={str(p):prior.link.sha(p) for p in paths},
        blind_fit_sha256=blind['frozen_fit_sha256'], stages=blind['stages'], reasons=dict(reasons),
        frame_count=seal['frames'], updates=state.updates, exact_hold_verified=True))
