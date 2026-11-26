"""Replay on the common M5 support, then calibrate and score the inertia scan."""

import argparse
from collections import Counter
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np

from capture_profile import CAUSAL, HERE, arm_path, arms, paired, prior, protocol
from profile_region import calibrate, nominal_region, scan, scanned_region, score_region
import study as causal


MATCHED = 'fixed_iz_over_mass'
CHANGED = 'fixed_iz'
METHODS = {'nominal': nominal_region, 'scan': scanned_region}


def replay(folder, plan):
    def compare(data, nominal, dt, config):
        return scan(data, nominal, dt, config, plan['profile'])

    allowed = {name: plan[name] for name in ('fit','tilt_sensor','static_bias')}
    with patch.object(causal, 'fit', compare):
        causal.replay(folder, allowed)


def confirmation(rows, flag, settings):
    first, sustained, start, last = None, None, None, None
    gap = causal.tick(settings['max_confirmation_gap_s'])
    duration = causal.tick(settings['persistence_s'])
    for entry in rows:
        if not entry['score'].get(flag):
            start, last = None, None
            continue
        time = {k:entry[k] for k in ('tick','wall_s','gate_s')}
        first = time if first is None else first
        if start is None or time['tick']-last['tick'] > gap:
            start = time
        if sustained is None and time['tick']-start['tick'] >= duration:
            sustained = dict(time, start_wall_s=start['wall_s'], start_gate_s=start['gate_s'])
        last = time
    return dict(first=first, sustained=sustained)


def summarize(rows, plan):
    threshold = plan['score']
    deadline = threshold['wall_deadline_s']
    counts = Counter(row['score']['reason'] for row in rows)
    measured = [r for r in rows if r['score']['reason'] == 'region']
    early = [r for r in measured if r['wall_s'] <= deadline]
    scores = [r['score'] for r in measured]
    widest = [s['max_relative_error'] for s in scores]
    point_errors = [s['point_error_pct'] for s in scores]
    rho_width = [s['rho_range_m2'][1]-s['rho_range_m2'][0] for s in scores if 'rho_range_m2' in s]
    ku_error = [s['ku_max_relative_error'] for s in scores if s['ku_max_relative_error'] is not None]
    both = confirmation(rows, 'confirms_both', threshold)
    all_three = confirmation(rows, 'confirms_three', threshold)
    sustained = both['sustained']
    covered = sum(s['true_pair_contained'] for s in scores)
    false_narrow = sum(s['false_narrow'] for s in scores)
    coverage = covered / len(scores) if scores else None
    return dict(attempts=len(rows), status=dict(counts), measured=len(scores), measured_before_deadline=len(early),
        contained=covered, containment=coverage, contained_before_deadline=sum(r['score']['true_pair_contained'] for r in early),
        true_rho_supported=sum(s['true_rho_node_contained'] is True for s in scores) if rho_width else None,
        narrow=sum(s['narrow'] for s in scores), false_narrow=false_narrow,
        false_narrow_before_deadline=sum(r['score']['false_narrow'] for r in early),
        out_of_band_narrow_point=sum(s['narrow'] and max(abs(x) for x in s['point_error_pct'][:2])
                                    > 100*threshold['ratio_tolerance'] for s in scores),
        correct_narrow=sum(s['confirms_both'] for s in scores),
        correct_narrow_before_deadline=sum(r['score']['confirms_both'] for r in early),
        confirm_both=both, confirm_three=all_three,
        median_max_relative_error_pct=(100*np.median(widest,axis=0)).tolist() if widest else None,
        median_ku_max_relative_error_pct=float(100*np.median(ku_error)) if ku_error else None,
        median_rho_width_m2=float(np.median(rho_width)) if rho_width else None,
        point_rmse_pct=np.sqrt(np.mean(np.asarray(point_errors)**2,axis=0)).tolist() if scores else None,
        qualifies=bool(sustained and sustained['wall_s'] <= deadline and sustained['gate_s'] <= threshold['gate_deadline_s']
            and not false_narrow and coverage >= plan['profile']['min_holdout_window_retention']))


def score_arm(folder, case, policy, record, calibration, plan):
    meta, fits, original, trace = record
    event = original['event']
    e = causal.tick(event['t'])
    gate = np.cumsum([i > e and r['gate_open'] == 'True' for i,r in enumerate(trace)]) * prior.PERIOD
    nominal = prior.NominalVehicleParameters(**meta['nominal'])
    rows = {method: [] for method in METHODS}
    mixed = 0
    for entry in fits:
        t = entry['tick']
        assert trace[t]['gate_open'] == 'True'
        if t < e:
            continue
        if entry['support']['earliest_dynamic_source_tick'] < e:
            mixed += 1
            continue
        timestamp = dict(tick=t, wall_s=round((t-e)*prior.PERIOD, 8), gate_s=round(float(gate[t]),8))
        for method, choose in METHODS.items():
            region = choose(entry, calibration, plan, nominal)
            scored = score_region(region, event['after'], event['rho_plant_after'], entry['nodes'])
            rows[method].append(dict(timestamp, score=scored))
    pure = [r for r in fits if r['support']['earliest_dynamic_source_tick'] >= e]
    assert all(len(x) == len(pure) for x in rows.values())
    prior.write_json(folder / 'scored-profiles.json', rows)
    by_deadline = min(len(gate)-1,e+causal.tick(plan['score']['wall_deadline_s']))
    return dict(case=case, policy=policy, event=event, gate_open_by_deadline_s=round(float(gate[by_deadline]),8),
        total_post_gate_open_s=round(float(gate[-1]),8), excluded_mixed=mixed,
        counts=meta['counts'], stages=meta['stages'], ax_guard=len(prior.read_json(folder/'ax-output-guard.json')),
        methods={m:summarize(entries,plan) for m,entries in rows.items()}, folder=str(folder))


def audit_pairs(records):
    by_seed = {}
    for (case, policy, folder), (_, _, original, rows) in records:
        by_seed.setdefault(case['seed'], {})[policy] = folder, original['event'], rows
    checks = []
    for seed, pair in by_seed.items():
        changed, c_event, c_rows = pair[CHANGED]
        matched, m_event, m_rows = pair[MATCHED]
        assert c_event['t'] == m_event['t'] and c_event['before'] == m_event['before'] and c_event['after'] == m_event['after']
        count = causal.tick(c_event['t'])
        assert c_rows[:count] == m_rows[:count]
        assert prior.link.sha(changed/'road-tilt-observations.csv') == prior.link.sha(matched/'road-tilt-observations.csv')
        checks.append(dict(seed=seed, exact_prefix_frames=count, same_tilt_hash=True,
            rho_before=m_event['rho_estimator'], rho_changed=c_event['rho_plant_after']))
    return checks


def main(output):
    plan = protocol()
    original = prior.read_json(output/'capture-frozen.json')
    workspace = paired.workspace_snapshot()
    assert original['protocol'] == plan and original['workspace'] == workspace
    assert all(prior.link.sha(Path(p)) == h for p,h in original['files'].items())
    tilt = CAUSAL.parent / '2026-11-23-member-b-ac07-independent-tilt'
    paths = [Path(__file__), HERE/'profile_region.py', CAUSAL/'study.py',
             CAUSAL/'fit_region.py', Path(causal.lateral.__file__), tilt/'tilt_source.py']
    freezes = {str(p):prior.link.sha(p) for p in paths}
    prior.write_json(output/'estimation-frozen.json', dict(files=freezes, protocol=plan))
    work = [(c,p,arm_path(output,c['seed'],p)) for c,p in arms(plan)]
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                    '--output',str(output),'--folder',str(f)],check=True):(c['seed'],p) for c,p,f in work}
        for job in as_completed(jobs):
            job.result()
            print('Sealed inertia scan', *jobs[job], flush=True)
    seals = {str(f):prior.link.sha(f/'blind-summary.json') for _,_,f in work}
    prior.write_json(output/'blind-seals.json', seals)

    development = [(c,p,f) for c,p,f in work if c['cohort']=='development']
    held = [(c,p,f) for c,p,f in work if c['cohort']=='held_out']
    dev_data = [causal.characterize(f,c,p) for c,p,f in development]
    base = causal.calibrate([r for r in dev_data if r[2]['policy']==MATCHED], plan)
    calibration = calibrate(dev_data, base, plan, causal.tick)
    rule = output/'development-calibration.json'
    prior.write_json(rule, calibration)
    rule_digest = prior.link.sha(rule)
    hold_data = [causal.characterize(f,c,p) for c,p,f in held]

    data = list(zip(development+held,dev_data+hold_data,strict=True))
    pair_checks = audit_pairs(data)
    runs = [score_arm(f,c,p,record,calibration,plan) for (c,p,f),record in data]
    modes = {}
    for method in METHODS:
        held_scores = [r for r in runs if r['case']['cohort']=='held_out']
        paired_confirmed = sum(all(next(r for r in held_scores if r['case']['seed']==seed
            and r['policy']==policy)['methods'][method]['qualifies'] for policy in (MATCHED,CHANGED))
            for seed in {r['case']['seed'] for r in held_scores})
        modes[method] = dict(confirmed_pairs=paired_confirmed, tested_pairs=len(held_scores)//2)
    assert prior.link.sha(rule) == rule_digest
    assert all(prior.link.sha(Path(f)/'blind-summary.json') == h for f,h in seals.items())
    assert all(prior.link.sha(Path(p)) == h for p,h in freezes.items())
    assert all(prior.link.sha(Path(p)) == h for p,h in original['files'].items())
    assert workspace == paired.workspace_snapshot()
    prior.write_json(output/'summary.json', dict(runs=runs, modes=modes, calibration=calibration,
        paired_capture_checks=pair_checks, total_frames=sum(r['counts']['frames'] for r in runs),
        blind_before_reference=True, ui_M6_locked=True, diagnostic_updates=0))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--folder',type=Path)
    args = parser.parse_args()
    if args.folder is None:
        main(args.output.resolve())
    else:
        p = protocol()
        replay(args.folder.resolve(), {k:p[k] for k in ('fit','tilt_sensor','static_bias','profile')})
