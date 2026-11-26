"""Score sealed estimates and compare the veto with the two-second rule."""

import argparse
import json
from pathlib import Path
from unittest.mock import patch

import numpy as np

from capture_regime import configuration, paired, prior, verify_sizes_and_hashes
from capture_stress import effective
from motion import CHANNELS
from run_confirm import read_csv
from run_regime import items
from score_motion import assess, rate
from score_regression import audit_transition, checkpoint, read_parameters, score_case


def fresh_reference(folder, case, plan, baseline):
    cap = prior.read_json(folder/'capture-seal.json')
    source, data, config = (Path(cap[key]) for key in ('source', 'data', 'config'))
    spec = next(c for c in baseline['cases'] if c['name'] == 'ac07_load300')
    plant = dict(spec, seed=case['seed'], event=[plan['load_at_s'], *spec['event'][1:]])

    def inertia(vehicle, mass, policy):
        return effective(vehicle, mass, case['rho_after_m2'])

    metrics = source/'metrics.json'
    if metrics.exists():
        result = prior.read_json(metrics)
    else:
        with patch.object(paired, 'effective_vehicle', inertia):
            result = paired.score_load(source, data, config, plant, case['name'], baseline['thresholds'])
    assert result['seed'] == case['seed'] and result['policy'] == case['name']
    assert result['event']['t'] == plant['event'][0] and Path(result['data']) == data
    assert prior.link.sha(source/'trace.csv') == result['runtime']['trace_sha256']
    assert prior.link.sha(data/(data.name+'-ego.csv')) == result['runtime']['ego_sha256']
    assert np.isclose(result['event']['rho_plant_after'], case['rho_after_m2'], rtol=0, atol=1e-12)
    gt = prior.table(data/(data.name+'-gt.csv'))
    return result, gt


def score_fresh(target, seal, fixed, reference, gt, thresholds, motion):
    rows, receipts = read_parameters(target, seal)
    event = reference['event']
    stamps = np.array([float(r['t']) for r in rows])
    assert np.array_equal(stamps, [float(r['t']) for r in gt])
    gate = np.array([r['gate_open'] == 'True' for r in rows])
    post = stamps >= event['t']
    params = np.where(post[:, None], event['after'], event['before'])
    delta = np.subtract(event['after'][:2], event['before'][:2])
    nominal = np.asarray(reference['runtime']['initial']['integral']['theta'])
    point = prior.score_event(rows, params, gate, stamps, event['t'], thresholds, delta != 0,
                              delta, nominal, 'profile', True)
    replayed = read_csv(target/'motion.csv.gz')
    assert all(a['t'] == b['t'] == c['t'] and a['gate_open'] == b['gate_open'] == c['gate_open']
               and a['score_valid'] == b['score_valid'] for a, b, c in zip(fixed, replayed, rows, strict=True))
    truth = np.array([[np.deg2rad(float(r['Ego yaw rate'])), float(r['Ego lateral velocity']),
                       float(r['Ego lateral acceleration'])] for r in gt])
    valid = np.array([r['score_valid'] == 'True' for r in fixed])
    values = {name: np.array([[float(r[name+'_'+key]) if r[name+'_'+key] else np.nan for key in CHANNELS]
                               for r in series]) for name, series in
              (('nominal', fixed), ('confirmed', replayed), ('edge', replayed))}
    assert all(np.isfinite(value[valid]).all() for value in values.values())
    at_ten = checkpoint(rows, stamps, gate, event, thresholds)
    common = valid & post & gate
    score = assess(truth, values, common, post & gate, motion)
    phases = None
    if common.any() and point['sustained_until_end']:
        entry = point['sustained_until_end']['t']
        before = stamps < entry
        column = CHANNELS.index('vy')
        peak = max(abs(truth[common, column]))
        phases = {}
        for label, mask in (('before', common & before), ('from_entry', common & ~before)):
            phases[label] = dict(frames=int(mask.sum()), error_pct={name:
                float(100*np.sqrt(np.mean((model[mask, column]-truth[mask, column])**2))/peak)
                if mask.any() and peak > 0 else None for name, model in values.items()})
    return dict(case=reference['policy'], policy=reference['policy'], event=event, frames=len(rows),
                receipts=len(receipts), data=reference['data'], trace=str(target/'parameters.csv'),
                tracking_audit=audit_transition(rows, receipts, event, thresholds['ratio_band_pct']),
                point=point, at_10s_open=at_ten, ac07_evaluable=at_ten is not None,
                motion=score, vy_by_phase=phases,
                hold_reasons=prior.read_json(target/'sealed.json')['counts'])


def decisions(folder):
    with (folder/'validation.jsonl').open(encoding='utf-8') as stream:
        return {r['tick']: r for r in map(json.loads, stream)}


def compare(candidate, control, folder):
    log = decisions(folder)
    vetoes = [r for r in log.values() if r['reason'] == 'pending_cancelled_model_change']
    if 'tracking_audit' not in control:
        return dict(vetoes=vetoes)
    current = candidate['tracking_audit']['mixed_receipts']
    old = control['tracking_audit']['mixed_receipts']
    return dict(vetoes=vetoes, baseline_mixed=[dict(r, new_decision=log.get(round(r['commit_s']/prior.PERIOD)),
                   retained=any(a['commit_s'] == r['commit_s'] and
                                a['proposal_oldest_s'] == r['proposal_oldest_s'] for a in current)) for r in old])


def check_pair(root, plan):
    caps = [prior.read_json(root/c['name']/'capture-seal.json') for c in plan['cases']]
    trace = [prior.table(Path(c['source'])/'trace.csv') for c in caps]
    dynamic = [prior.table(Path(c['data'])/'ac07_load300-ego.csv') for c in caps]
    count = round(plan['load_at_s']/prior.PERIOD)
    for a, b in (trace, dynamic):
        assert len(a) == len(b) and a[:count] == b[:count] and a[count:] != b[count:]
    assert len({prior.link.sha(Path(c['sensor'])) for c in caps}) == 1
    assert len({prior.link.sha(Path(c['config'])) for c in caps}) == 1
    return dict(equal_prefix_frames=count, same_road_tilt=True, same_m10_configuration=True)


def aggregate(reports, motion):
    groups = [r['motion'] for r in reports if 'motion' in r]
    checks = [r['tracking_audit'] for r in reports if 'tracking_audit' in r]
    straight = [r for r in reports if 'straight' in r]
    ac06 = [r for r in reports if r['case'] == 'ac06_cf10']
    ac07 = [r for r in reports if r['policy'] != 'regression']
    return dict(ac05_pass=[r['straight']['passes']['profile'] for r in straight],
                ac06_pass=[r['point']['pass_ratio_event'] for r in ac06],
                ac07_point_pass=sum(r['point']['pass_ratio_event'] for r in ac07), ac07_total=len(ac07),
                ac07_evaluable=sum(r['at_10s_open'] is not None for r in ac07),
                motion_grade=rate(groups, 'confirmed', motion), nominal_grade=rate(groups, 'nominal', motion),
                post_receipts=sum(r['post_receipts'] for r in checks),
                mixed_receipts=sum(len(r['mixed_receipts']) for r in checks),
                mixed_region_misses=sum(not u['region_contains_both'] for r in checks for u in r['mixed_receipts']),
                pure_region_misses=sum(r['pure_ratio_region_misses'] for r in checks))


def main(root):
    plan, archive, original, base = configuration()
    old_plan, m6, motion_archive, _ = original
    motion = base[-1]
    frozen = prior.read_json(root/'experiment-frozen.json')
    seals = prior.read_json(root/'all-predictions-sealed.json')
    folders = items(root, plan, original)
    expected = {str(dest/tag) for dest, _, new in folders for tag in ('veto', 'control') if new or tag == 'veto'}
    assert set(seals) == expected and frozen['protocol'] == plan
    assert frozen['workspace'] == paired.workspace_snapshot()
    all_hashes = dict(frozen['files'])
    for target, seal in seals.items():
        assert seal == prior.read_json(Path(target)/'parameters-sealed.json')
        all_hashes.update(seal['hashes'])
    assert all(prior.link.sha(Path(f)) == h for f, h in all_hashes.items())
    assert verify_sizes_and_hashes(root, [c['name'] for c in plan['cases']]) == prior.read_json(root/'source-seals.json')

    # Reference and event scoring begins after every candidate and comparator is sealed.
    baseline = prior.read_json(paired.PREVIOUS/'protocol.json')
    source_scores = prior.read_json(m6/'summary.json')['cases']
    keyed = {('controls/'+r['case'] if r['policy'] == 'regression' else
              f"seed-{r['case']['seed']}/{r['policy']}"): r for r in source_scores}
    previous = prior.read_json(archive/'summary.json')['cases']
    prior_motion = prior.read_json(motion_archive/'all-traces-sealed.json')
    archived = []
    for label, control in zip(old_plan['cases'], previous, strict=True):
        dest = root/'archived'/label/'veto'
        candidate = score_case(dest, m6/label, motion_archive/label, keyed[label], seals[str(dest)],
                               prior_motion[label], baseline, motion)
        assert candidate['case'] == control['case'] and candidate['policy'] == control['policy']
        archived.append(dict(name=label, candidate=candidate, control=control,
                             comparison=compare(candidate, control, dest)))

    fresh = []
    for case in plan['cases']:
        name = case['name']
        folder = root/'fresh'/name
        reference, gt = fresh_reference(root/name, case, plan, baseline)
        fixed = read_csv(root/name/'motion.csv.gz')
        tested = {k: score_fresh(folder/tag, seals[str(folder/tag)], fixed, reference, gt,
                                 baseline['thresholds'], motion) for k, tag in
                  (('candidate', 'veto'), ('control', 'control'))}
        fresh.append(dict(name=name, **tested, comparison=compare(tested['candidate'], tested['control'], folder/'veto')))

    details = {name: {k: aggregate([p[k] for p in value], motion) for k in ('candidate', 'control')}
               for name, value in (('archived', archived), ('fresh', fresh))}
    assert all(prior.link.sha(Path(f)) == h for f, h in all_hashes.items())
    assert frozen['workspace'] == paired.workspace_snapshot()
    prior.write_json(root/'summary.json', dict(archived=archived, fresh=fresh, aggregates=details,
        matched_inputs=check_pair(root, plan), calibration=prior.read_json(root/'change-calibration.json'),
        references_opened_after_seal=True, UI_M6_locked=True, upstream_updates=0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    main(parser.parse_args().output.resolve())
