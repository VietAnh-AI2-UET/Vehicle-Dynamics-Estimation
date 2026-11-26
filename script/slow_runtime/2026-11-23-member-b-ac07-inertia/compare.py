"""Paired AC-07 plant-only inertia intervention and AC-05/06 regression run."""

import argparse
from collections import Counter
import csv
from dataclasses import asdict, replace
import importlib.util
from pathlib import Path
import subprocess
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
PREVIOUS = HERE.parent / '2026-11-23-member-b-slow-ac'
PREVIOUS_RUN = PREVIOUS / 'run-verified'

spec = importlib.util.spec_from_file_location('slow_ac_20261123', PREVIOUS / 'replay.py')
prior = importlib.util.module_from_spec(spec)
spec.loader.exec_module(prior)


def effective_vehicle(vehicle, added_mass, policy):
    if policy == 'fixed_iz_over_mass' and added_mass != 0:
        return replace(vehicle, Iz=vehicle.Iz * (vehicle.m + added_mass) / vehicle.m)
    if policy not in ('fixed_iz', 'fixed_iz_over_mass'):
        raise ValueError(f'Unknown plant inertia policy {policy}')
    return vehicle


def generate_arm(folder, case, prior_protocol, policy):
    config = prior.write_inputs(folder/'config', case, prior_protocol)
    integration_step = prior.m10.step

    def step(state, driver, active, vehicle, dt):
        # Keep the same M10 driver and state integration. Only the vehicle
        # inertia supplied to the physics step changes under the load.
        return integration_step(state, driver, active, effective_vehicle(vehicle, active.m_add, policy), dt)

    if policy == 'fixed_iz_over_mass':
        with patch.object(prior.m10, 'step', step):
            prior.m10.run(config, folder/'datasets')
    else:
        prior.m10.run(config, folder/'datasets')
    return config, folder/'datasets'/case['name']


def parameter_truth(vehicle, change):
    mass = vehicle.m + change.m_add_kg
    cf, cr = vehicle.Cf * change.Cf_scale / mass, vehicle.Cr * change.Cr_scale / mass
    return [cf, cr, (vehicle.lr/cf-vehicle.lf/cr)/(vehicle.lf+vehicle.lr)]


def score_load(folder, dataset, config, case, policy, thresholds):
    name = case['name']
    trace = folder/'trace.csv'
    rows = prior.table(trace)
    info = prior.read_json(folder/'runtime.json')
    gt = prior.table(dataset/(name+'-gt.csv'))
    sim_truth = prior.table(dataset/(name+'-sim-truth.csv'))
    measured_config, vehicle, (before, after) = prior.load_inputs(config)
    assert measured_config.seed == case['seed']
    event = after.t
    assert tuple(case['event']) == (event, after.Cf_scale, after.Cr_scale, after.m_add_kg)
    t = np.array([float(row['t']) for row in rows])
    assert np.array_equal(t, [float(row['t']) for row in gt])
    assert np.array_equal(t, [float(row['t']) for row in sim_truth])
    assert np.allclose(np.diff(t), prior.PERIOD, rtol=0, atol=1e-9)
    assert prior.link.sha(trace) == info['trace_sha256']
    assert prior.link.sha(dataset/(name+'-ego.csv')) == info['ego_sha256']
    gate = np.array([row['gate_open']=='True' for row in rows])
    pre, post = parameter_truth(vehicle, before), parameter_truth(vehicle, after)
    truth = np.where((t>=event)[:,None], post, pre)
    change = np.subtract(post[:2], pre[:2])
    n = info['nominal']
    iz_after = effective_vehicle(vehicle, after.m_add_kg, policy).Iz
    event_info = dict(t=event, before=pre, after=post, mass_before=vehicle.m, mass_after=vehicle.m+after.m_add_kg,
        Iz_before=vehicle.Iz, Iz_after=iz_after, rho_plant_after=iz_after/(vehicle.m+after.m_add_kg),
        rho_estimator=n['inertia_kgm2']/n['mass_kg'], at_event_ay_mps2=float(gt[np.searchsorted(t,event)]['Ego lateral acceleration']))
    metrics = {}
    for method in prior.METHODS:
        score = prior.score_event(rows, truth, gate, t, event, thresholds, change!=0, change,
                                  np.array(info['initial'][method]['theta']), method, True)
        theta = np.array([[float(row[method+'_'+key]) for key in ('Cf_m','Cr_m','K_us')] for row in rows])
        error = abs(100*(theta/truth-1))
        band = np.all(error[:,:2]<=thresholds['ratio_band_pct']+1e-9,axis=1)
        band_ku = error[:,2]<=thresholds['ku_band_pct_exploratory']+1e-9
        score['first_joint_band_without_detection'], score['sustained_joint_band_without_detection'] = prior.band_entries(
            t, (t>=event)&band, gate, event, thresholds['persistence_s'])
        score['first_required_band_without_detection'], score['sustained_required_band_without_detection'] = prior.band_entries(
            t, (t>=event)&band&band_ku, gate, event, thresholds['persistence_s'])
        metrics[method] = score
    post_event_reasons = {key: dict(Counter(row[key] for row, stamp in zip(rows,t) if stamp>=event))
        for key in ('native_reason','projection','gate_reason','rls_reason','integral_reason')}
    result = dict(seed=case['seed'], policy=policy, name=name, event=event_info, data=str(dataset), trace=str(trace),
        runtime=info, methods=metrics, post_event_reasons=post_event_reasons)
    prior.write_json(folder/'metrics.json',result)
    return result


def compare_pair(fixed, matched, name):
    baseline_data, varied_data = Path(fixed['data']), Path(matched['data'])
    baseline_gt = prior.table(baseline_data/(name+'-gt.csv'))
    varied_gt = prior.table(varied_data/(name+'-gt.csv'))
    t = np.array([float(r['t']) for r in baseline_gt])
    event = fixed['event']['t']
    prefix, post = t<=event, t>event
    assert np.array_equal(t, [float(r['t']) for r in varied_gt])
    for a,b,stamp in zip(baseline_gt,varied_gt,t):
        if stamp < event:
            assert a == b
        elif stamp == event:
            assert all(a[key]==b[key] for key in a if key != 'Ego roll rate')
    assert all(a['Steering robot command']==b['Steering robot command'] for a,b in zip(baseline_gt,varied_gt))
    baseline_ego = prior.table(baseline_data/(name+'-ego.csv'))
    varied_ego = prior.table(varied_data/(name+'-ego.csv'))
    assert all(a==b for a,b,p in zip(baseline_ego,varied_ego,prefix) if p)
    assert all(prior.link.sha(baseline_data/p)==prior.link.sha(varied_data/p)
        for p in ('vehicle-measured.csv','vehicle-reference.csv'))
    assert fixed['event']['after']==matched['event']['after']
    assert matched['event']['rho_plant_after']==matched['event']['rho_estimator']
    assert fixed['event']['rho_estimator']==matched['event']['rho_estimator']
    a,b = (prior.table(Path(run['trace'])) for run in (fixed,matched))
    assert all(x==y for x,y,keep in zip(a,b,prefix) if keep)
    gate_a,gate_b = (np.array([r['gate_open']=='True' for r in trace]) for trace in (a,b))
    yaw_gap = abs(np.array([float(x['Ego yaw rate'])-float(y['Ego yaw rate']) for x,y in zip(baseline_gt,varied_gt)]))
    different = post & (yaw_gap>1e-8)
    assert different.any()
    compare_config_dir = baseline_data.parents[1]/'config'
    matched_config_dir = varied_data.parents[1]/'config'
    assert all(prior.link.sha(path)==prior.link.sha(matched_config_dir/path.name) for path in compare_config_dir.iterdir())
    intersection = post & gate_a & gate_b
    return dict(seed=fixed['seed'], identical_prefix_frames_including_event=int(prefix.sum()),
        same_command=True, same_vehicle_reference_and_mass_schedule=True, only_plant_inertia_intervened=True,
        first_yaw_divergence_t=float(t[different][0]), max_abs_yaw_difference_degps=float(yaw_gap.max()),
        gate_common_post_s=float(intersection.sum()*prior.PERIOD),
        gate_fixed_only_post_s=float((post&gate_a&~gate_b).sum()*prior.PERIOD),
        gate_matched_only_post_s=float((post&~gate_a&gate_b).sum()*prior.PERIOD))


def regressions(output, cases, protocol, thresholds):
    summaries = {item['name']: item for item in prior.read_json(PREVIOUS_RUN/'summary.json')['results']}
    profile = prior.link.IntegratedProfile(**protocol['sensor_profile'])
    records = []
    for case in cases:
        name = case['name']
        dataset = PREVIOUS_RUN/'datasets'/name
        run = output/'regression'/name
        info = prior.capture(run, dataset, name, protocol['vehicle'], profile)
        old = summaries[name]['runtime']
        assert info['ego_sha256']==old['ego_sha256']
        assert info['trace_sha256']==old['trace_sha256'], name
        records.append((run, dataset, PREVIOUS_RUN/'configs'/name/(name+'.yaml'), case))
    # Capture all regression estimates before scoring their references.
    checks = []
    for record in records:
        item = prior.score(*record, thresholds)
        old = summaries[item['name']]
        fields = ('straight',) if 'straight' in item else ('methods', 'event')
        assert all(item[field]==old[field] for field in fields), item['name']
        checks.append(dict(name=item['name'], exact_trace_parity=True, exact_score_parity=True,
            verdict=item['straight']['passes'] if 'straight' in item else {
                method: score['pass_ratio_event'] for method,score in item['methods'].items()},
            trace=item['trace']))
    return checks


def workspace_snapshot():
    git = lambda *args: subprocess.check_output(['git',*args],cwd=ROOT,text=True)
    paths = set(git('diff','--name-only','HEAD').splitlines()) | set(git('ls-files','--others','--exclude-standard').splitlines())
    return dict(status=git('status','--short','--branch'), worktrees=git('worktree','list'),
                dirty_file_hashes={p:prior.link.sha(ROOT/p) for p in sorted(paths) if (ROOT/p).is_file()})


def write_summary_csv(output, runs):
    with (output/'comparison.csv').open('x',encoding='utf-8',newline='') as f:
        fields = ('seed','policy','method','updates_after','M5_open_s','Cf_m','Cr_m','K_us',
                  'error_Cf_pct','error_Cr_pct','error_K_us_pct','rmse_Cf_pct','rmse_Cr_pct','rmse_K_us_pct',
                  'joint_band_coverage_pct','required_band_coverage_pct','stable_confirmation_wall_s',
                  'stable_confirmation_gate_s','pass','time_status')
        writer=csv.DictWriter(f,fieldnames=fields)
        writer.writeheader()
        for run in runs:
            for method, metric in run['methods'].items():
                stable=metric['sustained_until_end'] or {}
                values = (run['seed'],run['policy'],method,metric['post_event_updates'],metric['post_event_gate_open_s'],
                          *metric['final'],*metric['final_error_pct'],*metric['post_event_rmse_pct'],
                          100*metric['joint_10pct_coverage'],100*metric['required_band_coverage'],
                          stable.get('confirmation_wall_s'),stable.get('confirmation_gate_open_s'),
                          metric['pass_ratio_event'],metric['time_target_status'])
                writer.writerow(dict(zip(fields,values)))


def main(output):
    output.mkdir(parents=True)
    before = workspace_snapshot()
    protocol = prior.read_json(HERE/'protocol.json')
    prior_protocol = prior.read_json((HERE/protocol['prior_protocol']).resolve())
    old_frozen = prior.read_json(PREVIOUS_RUN/'frozen.json')
    for file,digest in old_frozen['files'].items():
        path = Path(file)
        if path == PREVIOUS/'replay.py':
            path = PREVIOUS_RUN/'replay-frozen.py'
        assert prior.link.sha(path)==digest, path
    paths = [Path(__file__),HERE/'protocol.json', PREVIOUS/'replay.py', PREVIOUS/'protocol.json', PREVIOUS_RUN/'summary.json']
    paths.extend(Path(p) for p in old_frozen['files'] if Path(p) != PREVIOUS/'replay.py')
    paths.extend(sorted((prior.RESEARCH/'benchmarks').glob('*.py')))
    frozen = {str(p):prior.link.sha(p) for p in paths}
    prior.write_json(output/'frozen.json',dict(protocol=protocol, base_protocol=prior_protocol,
        files=frozen, profile=asdict(prior.link.IntegratedProfile(**prior_protocol['sensor_profile']))))

    base_case = next(c for c in prior_protocol['cases'] if c['name']==protocol['load_case'])
    pairs = []
    profile = prior.link.IntegratedProfile(**prior_protocol['sensor_profile'])
    for seed in protocol['paired_seeds']:
        pair = []
        case = dict(base_case, seed=seed)
        for policy in protocol['inertia_policies']:
            folder = output/f'seed-{seed}'/policy
            config,dataset=generate_arm(folder,case,prior_protocol,policy)
            run=folder/'trace'
            print(f'{seed} {policy}',flush=True)
            prior.capture(run,dataset,case['name'],prior_protocol['vehicle'],profile)
            pair.append((run,dataset,config,case,policy,prior_protocol['thresholds']))
        pairs.append(pair)

    scored, checks = [], []
    for pair in pairs:
        fixed, matched = [score_load(*record) for record in pair]
        checks.append(compare_pair(fixed,matched,base_case['name']))
        scored.extend((fixed,matched))
    old = next(r for r in prior.read_json(PREVIOUS_RUN/'summary.json')['results'] if r['name']==base_case['name'])
    assert scored[0]['runtime']['ego_sha256']==old['runtime']['ego_sha256']
    assert scored[0]['runtime']['trace_sha256']==old['runtime']['trace_sha256']
    for method in prior.METHODS:
        assert all(scored[0]['methods'][method][key]==value for key,value in old['methods'][method].items())
    regress_cases = [c for c in prior_protocol['cases'] if c['name'] in protocol['regression_cases']]
    regression_checks = regressions(output,regress_cases,prior_protocol,prior_protocol['thresholds'])
    assert all(prior.link.sha(Path(p))==digest for p,digest in frozen.items())
    assert workspace_snapshot()==before
    prior.write_json(output/'summary.json',dict(runs=scored,pair_checks=checks,regression_checks=regression_checks,
        prior_fixed_arm_exact=True, paired_capture_closed_before_scoring=True, inputs_and_ui_workspace_preserved=True,
        total_paired_frames=sum(r['runtime']['counts']['frames'] for r in scored)))
    write_summary_csv(output,scored)
    print(f'Completed {len(scored)} paired runs and {len(regression_checks)} regression runs',flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
