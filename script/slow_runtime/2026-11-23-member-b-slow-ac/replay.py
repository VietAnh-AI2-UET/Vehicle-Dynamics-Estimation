"""M10 generation, isolated B -> M5 -> both M6 methods, then offline scoring."""

import argparse
from collections import Counter
from contextlib import contextmanager
import csv
from dataclasses import asdict, replace
import gzip
import hashlib
import importlib.util
import io
import json
from math import cos, pi, radians
from pathlib import Path
import sys
from unittest.mock import patch

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
RESEARCH = HERE.parent / 'state-b-guard-research'
BASELINE = HERE.parent / '2026-11-22-member-b-slow-link'
LEGACY = ROOT / 'data/develop-be6fb93-eval-20261117'
sys.path.insert(0, str(ROOT))
# Load the current M10 from the UI workspace before the research tree is added.
from script.sim import run as m10
from script.sim.config import load_inputs

spec = importlib.util.spec_from_file_location('slow_link_20261122', BASELINE / 'replay.py')
link = importlib.util.module_from_spec(spec)
spec.loader.exec_module(link)

from benchmarks.bank_m3_io import table
from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m6_demo import rls_settings
from benchmarks.simulation_estimates_io import read_inputs
from vde.isolated_force_rls import ForceIntervalBuilder, IsolatedForceRLS, IsolatedPermit
from vde.state_estimator import NominalVehicleParameters
from vde.yaw_integral_m6 import YawIntegralConfig

METHODS = ('rls', 'integral')
PERIOD = .01


def write_json(path, value):
    link.dump(path, value)


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def write_inputs(path, spec, protocol):
    name = spec['name']
    path.mkdir(parents=True)
    vehicle = protocol['vehicle']
    template = ROOT / 'script/sim/configs'
    vehicle_rows = table(template / 'vehicle-true.csv')
    with (path / 'vehicle-true.csv').open('x', encoding='utf-8', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=list(vehicle_rows[0]))
        writer.writeheader()
        for row in vehicle_rows:
            key = row['parameter']
            writer.writerow(dict(row, value=vehicle.get(key, row['value'])))
    config = yaml.safe_load((template / (spec['kind'] + '.yaml')).read_text(encoding='utf-8'))
    scenario = {key: value for key, value in protocol['common_maneuver'].items()
                if spec['kind'] != 'straight' or key in ('v_start_kmh', 'v_end_kmh', 'standstill_s')}
    config.update(seed=spec['seed'], duration_s=spec['duration_s'], dt=PERIOD,
                  scenario=dict(type=spec['kind'], **scenario))
    acquisition = link.IntegratedProfile(**protocol['sensor_profile'])
    config['sensors']['noise_std'].update(yaw_rate_degs=acquisition.gyro_std_degs,
        ay=acquisition.ay_std_mps2, ax=acquisition.ax_std_mps2, speed_kmh=acquisition.speed_std_kmh)
    config['sensors']['road_slope_error_pct'] = acquisition.slope_std_pct
    config_path = path / (name + '.yaml')
    config_path.write_text(yaml.safe_dump(config, sort_keys=False), encoding='utf-8')
    header = (template / 'sine_sweep-disturbance.csv').read_text(encoding='utf-8').splitlines()[0]
    changes = [(0, 1, 1, 0)]
    if 'event' in spec:
        changes.append(spec['event'])
    with (path / (name + '-disturbance.csv')).open('x', encoding='utf-8', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(header.split(','))
        for t, cf, cr, added_mass in changes:
            writer.writerow((t, 0, 0, .3, .02, .05, cf, cr, added_mass, 0))
    return config_path


def generate(output, case, protocol):
    config = write_inputs(output / 'configs' / case['name'], case, protocol)
    datasets = output / 'datasets'
    if 'steering_taper_s' not in case:
        return m10.run(config, datasets)
    start, stop = case['steering_taper_s']
    original_driver = m10.driver_input

    def maneuver(driver_config, vehicle, state):
        command = original_driver(replace(driver_config, duration_s=30.), vehicle, state)
        if state.t >= stop:
            return replace(command, delta_sw_cmd=0.)
        if state.t <= start:
            return command
        factor = (1 + cos(pi * (state.t - start) / (stop - start))) / 2
        return replace(command, delta_sw_cmd=command.delta_sw_cmd * factor)

    # Use the normal M10 state stepping, sensor generation and writers.
    with patch.object(m10, 'driver_input', maneuver):
        return m10.run(config, datasets)


def admitted_view(packet):
    """Reuse the 22/11 projection and audit the actual current measurement rows."""
    view, reason = link.lateral_view(packet)
    if reason == 'exact_lateral_marginal':
        producer = packet.estimate.bias_producer
        updates = producer.source_updates
        support = producer.ay_bias.support
        t = packet.sample.raw.t
        if (len(updates) == len(set(updates)) and len(support) == len(dict(support))
                and tuple(producer.measurement_support) == tuple((name, t) for name in updates)
                and set(updates) <= {'ay', 'wheel_yaw'}
                and all(dict(support).get(name) == t for name in updates)):
            return view, reason
        reason = 'accepted_measurements_mismatch'
    return replace(packet, estimate=replace(packet.estimate,
        native=replace(packet.estimate.native, valid=False, reason=reason))), reason


def check_update(before, result, decision, source_begin, time):
    if result.updated:
        assert decision.gate_open and decision.observation_added
        assert decision.state_qualified and decision.correction_qualified
        assert not decision.prediction and not decision.degraded and time <= decision.valid_until_t
        assert source_begin is not None and source_begin <= time
        assert result.update_count == before.update_count + 1
        covariance = np.asarray(result.covariance)
        assert np.isfinite(covariance).all() and np.linalg.eigvalsh(covariance).min() > 0
    else:
        assert (result.theta, result.covariance, result.update_count) == (
            before.theta, before.covariance, before.update_count)


def add_result(row, method, result, reason, source_start, source_end, nominal):
    cf, cr = result.theta
    row.update({method + '_' + key: value for key, value in dict(
        Cf_m=cf, Cr_m=cr, K_us=(nominal.lr_m/cf-nominal.lf_m/cr)/(nominal.lf_m+nominal.lr_m),
        updated=result.updated, updates=result.update_count, reason=reason,
        covariance=json.dumps(result.covariance), sigma_cf=result.covariance[0][0]**.5,
        sigma_cr=result.covariance[1][1]**.5, support_begin=source_start, support_end=source_end).items()})


def capture(folder, dataset, name, vehicle, profile):
    folder.mkdir(parents=True)
    archive = folder / 'packets.jsonl.gz'
    counts = Counter()
    reasons = {name: Counter() for name in ('projection', 'm5', 'm5_blockers', 'B', 'rls', 'integral')}
    with estimation_guard():
        # Runtime configuration consists of sensor settings and declared nominal values.
        measured = {r['parameter']: float(r['value']) for r in table(dataset / 'vehicle-measured.csv')}
        nominal = NominalVehicleParameters(measured['m'], vehicle['Iz'], measured['lf'], measured['lr'],
                                            vehicle['Cf'], vehicle['Cr'], measured['steering_ratio'])
        base_settings = synthetic_settings('straight')
        settings = replace(base_settings, nominal=nominal,
            ekf=replace(base_settings.ekf, yaw_variance=radians(profile.gyro_std_degs)**2))
        ego = dataset / (name + '-ego.csv')
        records = list(read_inputs(ego, 'slow-ac:' + name, settings.ekf.coordinate_contract))
        first = records[0].sample
        end_t = records[-1].sample.raw.t
        session = link.GradeCrossingSession(settings, first, clock_id='research-bank-clock', end_t=end_t, profile=profile)
        gate = link.M3M5Observer(nominal, session.binding, *link.upstream.experimental_settings())
        sensor_evidence = session.backend.pilot.evidence.sensors
        permit_args = (session.binding, first.m3_epoch, link.nominal_signature(nominal),
                       sensor_evidence.information_t, sensor_evidence.valid_until_t, 'local:slow-ac-isolated-comparison')
        integral = link.YawIntegralM6(nominal, link.YawLearningPermit(*permit_args))
        rls_permit = IsolatedPermit(*permit_args)
        intervals = ForceIntervalBuilder(nominal, rls_permit)
        rls = IsolatedForceRLS(nominal, rls_settings(), rls_permit)
        initial = {method: asdict(estimator.result()) for method, estimator in (('rls', rls), ('integral', integral))}
        with gzip.open(archive, 'xt', encoding='utf-8', compresslevel=3) as packets, \
             gzip.open(folder / 'integral-fits.jsonl.gz', 'xt', encoding='utf-8', compresslevel=3) as fits, \
             gzip.open(folder / 'rls-observations.jsonl.gz', 'xt', encoding='utf-8', compresslevel=3) as observations, \
             (folder / 'trace.csv').open('x', encoding='utf-8', newline='') as f:
            writer = None
            for record in records:
                sample = record.sample
                raw = sample.raw
                est = session.step(sample, record.road_slope)
                packet = link.ObservationPacket(sample, est, session.backend.pilot.evidence,
                                                session.parameters, session.clock_id)
                view, projection = admitted_view(packet)
                d = gate.update(view)
                assert not d.gate_open or projection == 'exact_lateral_marginal'
                assert est.m6_locked and not est.learning_allowed and est.parameter_version == 0
                assert packet.parameters.version == 0 and d.m6_locked and not d.learning_allowed
                line = link.pack(packet, d)
                packets.write(line)
                digest = hashlib.sha256(line.encode('utf-8')).hexdigest()
                item = link.raw_item(json.loads(line), digest, archive)
                assert item.yaw_rate.source_t == raw.t and item.yaw_rate == raw.ego.r

                before = integral.result()
                yi = integral.step(item)
                window = yi.window
                check_update(before, yi, d, window.start_t if window else None, raw.t)
                if yi.attempted:
                    fits.write(json.dumps(asdict(yi), allow_nan=False) + '\n')

                before = rls.result()
                interval = intervals.update(view, d)
                step = rls.update_force(view, d, interval)
                obs = step.interval
                check_update(before, step.result, d, obs.source_start_t if obs else None, raw.t)
                if obs is not None:
                    observations.write(json.dumps(asdict(step), allow_nan=False) + '\n')

                row = dict(t=raw.t, cycle=raw.frame_id.cycle_id, m3_epoch=sample.m3_epoch,
                    clock_id=packet.clock_id, projection=projection, gate_open=d.gate_open,
                    gate_reason=d.reason, gate_blockers=json.dumps(d.blockers), state_qualified=d.state_qualified,
                    valid_until_t=d.valid_until_t, m3_parameter_version=est.parameter_version,
                    native_reason=est.native.reason, measurement_updates=json.dumps(est.bias_producer.source_updates),
                    gyro_source_t=item.yaw_rate.source_t, speed_source_t=raw.ego.v.source_t, raw_ay=raw.ay.value,
                    vy=est.vy.value, yaw=est.yaw.value, ay_corr=est.ay_corr.value,
                    integral_attempted=yi.attempted, integral_residual=yi.normalized_residual,
                    packet_sha256=digest, upstream_M6_locked=True)
                add_result(row, 'integral', yi, yi.reason, window.start_t if window else None,
                           window.end_t if window else None, nominal)
                add_result(row, 'rls', step.result, step.reason, obs.source_start_t if obs else None,
                           obs.source_end_t if obs else None, nominal)
                if writer is None:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                writer.writerow(row)
                counts.update(frames=1, gate_open=d.gate_open, B_qualified=d.state_qualified,
                              rls_updates=step.result.updated, integral_updates=yi.updated)
                for key, reason in (('projection', projection), ('m5', d.reason), ('B', est.native.reason),
                                    ('rls', step.reason), ('integral', yi.reason)):
                    reasons[key][reason] += 1
                reasons['m5_blockers'].update(d.blockers)
        info = dict(dataset=str(dataset), nominal=asdict(nominal), counts=dict(counts), initial=initial,
                    reasons={key: dict(value) for key, value in reasons.items()},
                    profile=asdict(profile), exact_freeze_all_skips=True, ui_M6_locked=True,
                    ego_sha256=link.sha(ego), trace_sha256=link.sha(folder/'trace.csv'))
        write_json(folder/'runtime.json', info)
    print(name, dict(counts), flush=True)
    return info


def scoring_only_guard(original):
    def checked(path, *args, **kwargs):
        if isinstance(path, (str, Path, bytes)) and str(path).lower().rstrip("'").endswith((
                '-gt.csv', '-sim-truth.csv', '-disturbance.csv', 'vehicle-reference.csv', 'vehicle-true.csv', '.yaml', '.yml')):
            raise AssertionError('Scoring or simulation inputs cannot be read during estimation')
        return original(path, *args, **kwargs)
    return checked


@contextmanager
def estimation_guard():
    with patch('builtins.open', scoring_only_guard(open)), patch('io.open', scoring_only_guard(io.open)), \
         patch.object(Path, 'open', scoring_only_guard(Path.open)):
        yield


def rows_in(t, low, high):
    return (t >= low) & (t <= high)


def band_entries(t, good, gate, event, persistence):
    """Time counts each 10 ms right-ended interval once and excludes the event tick."""
    exposed = np.cumsum(np.where(t > event, gate, False))*PERIOD
    length = round(persistence/PERIOD) + 1
    starts = np.flatnonzero(np.convolve(good.astype(int), np.ones(length, dtype=int), 'valid') == length) if len(t) >= length else []

    def describe(i):
        j = i + length - 1
        return dict(t=float(t[i]), confirmation_t=float(t[j]), wall_s=float(t[i]-event),
            confirmation_wall_s=float(t[j]-event), gate_open_s=float(exposed[i]),
            confirmation_gate_open_s=float(exposed[j]))

    first = describe(starts[0]) if len(starts) else None
    last_bad = np.flatnonzero(~good)
    tail = int(last_bad[-1]+1) if len(last_bad) else 0
    sustained = describe(tail) if len(t)-tail >= length else None
    return first, sustained


def score_straight(rows, gt, scope, thresholds, after_learning):
    t = np.array([float(r['t']) for r in rows])
    indices = np.flatnonzero(rows_in(t, *scope))
    actual = [gt[i] for i in indices]
    commands = dict(min_vx=min(float(r['Ego forward velocity']) for r in actual),
        max_abs_yaw=max(abs(float(r['Ego yaw rate'])) for r in actual),
        max_abs_vy=max(abs(float(r['Ego lateral velocity'])) for r in actual),
        max_abs_swa=max(abs(float(r['Steering robot angle'])) for r in actual),
        max_abs_ay=max(abs(float(r['Ego lateral acceleration'])) for r in actual))
    straight = (commands['min_vx'] >= thresholds['straight_min_speed_mps']
        and commands['max_abs_yaw'] <= thresholds['straight_max_abs_yaw_degps']
        and commands['max_abs_vy'] <= thresholds['straight_max_abs_vy_mps']
        and commands['max_abs_swa'] <= thresholds['straight_max_abs_steer_deg']
        and commands['max_abs_ay'] <= thresholds['straight_max_abs_ay_mps2'])
    methods = {}
    before = rows[indices[0]-1]
    for key in METHODS:
        values = (key+'_Cf_m', key+'_Cr_m', key+'_covariance', key+'_updates')
        unchanged = all(all(rows[i][v] == before[v] for v in values) for i in indices)
        methods[key] = dict(exact_hold=unchanged, updates_in_scope=sum(rows[i][key+'_updated']=='True' for i in indices),
            updates_before_scope=int(before[key+'_updates']))
    duration = float(t[indices[-1]]-t[indices[0]])
    open_frames = sum(rows[i]['gate_open']=='True' for i in indices)
    passes = {key: bool(straight and duration>=60 and open_frames==0 and m['exact_hold']
                        and m['updates_in_scope']==0 and (not after_learning or m['updates_before_scope']>0))
              for key,m in methods.items()}
    return dict(duration_s=duration, physical_straight=straight, physical=commands, gate_open_frames=open_frames,
                methods=methods, passes=passes)


def score_event(rows, truth, gate, t, event, thresholds, affected, step, nominal_ratios, method, load_case):
    band = thresholds['ratio_band_pct']
    pred = np.array([[float(r[method+'_'+field]) for field in ('Cf_m','Cr_m','K_us')] for r in rows])
    diff = pred-truth
    relative = 100 * diff / truth
    post = t>=event
    updates = np.array([r[method+'_updated']=='True' for r in rows])
    post_update = post & updates
    support = np.array([float(r[method+'_support_begin']) if r[method+'_support_begin'] else -np.inf for r in rows])
    post_support = post_update & (support>=event)
    detected_move = np.all((pred[:, :2]-nominal_ratios)[:, affected]*np.sign(step[affected]) >=
                          abs(step[affected])*thresholds['detection_fraction_of_true_step']-1e-12, axis=1)
    detected = post_support & detected_move
    detection_times = t[detected]
    observed = np.maximum.accumulate(detected)
    joint = (np.max(abs(relative[:, :2]), axis=1) <= band+1e-9)
    if load_case:
        required_band = joint & (abs(relative[:, 2]) <= thresholds['ku_band_pct_exploratory']+1e-9)
    else:
        required_band = joint
    first, sustained = band_entries(t, required_band & post & observed & detected_move, gate, event,
                                     thresholds['persistence_s'])
    joint_first, joint_sustained = band_entries(t, joint & post & observed & detected_move, gate, event,
                                                 thresholds['persistence_s'])

    def rmse(mask, error):
        return np.sqrt(np.mean(error[mask]**2,axis=0)).tolist() if mask.any() else None

    sigma = np.array([[float(r[method+'_sigma_cf']), float(r[method+'_sigma_cr'])] for r in rows])
    pre_sigma = sigma[np.flatnonzero(t<event)[-1]]
    exposure = float(np.count_nonzero((t>event)&gate)*PERIOD)
    # A confirmed entry by 10 s answers the time target even when total exposure is shorter.
    time_status = ('pass' if first and first['confirmation_gate_open_s']<=thresholds['max_gate_open_s'] else
                   'insufficient_open_time' if not first and exposure<thresholds['max_gate_open_s'] else 'fail')
    final_band = bool(required_band[-1])
    sigma_decreased = bool(np.all(sigma[-1, affected] < pre_sigma[affected]))
    return dict(final=pred[-1].tolist(), reference_end=truth[-1].tolist(), final_error_pct=relative[-1].tolist(),
        post_event_rmse=rmse(post,diff), post_event_rmse_pct=rmse(post,relative),
        post_gate_open_rmse_pct=rmse(post&gate,relative), joint_10pct_coverage=float(np.mean(joint[post])),
        required_band_coverage=float(np.mean(required_band[post])), first_persistent_band=first,
        sustained_until_end=sustained, first_persistent_joint_ratio_band=joint_first,
        sustained_joint_ratio_band=joint_sustained, detected=bool(len(detection_times)),
        detection_t=float(detection_times[0]) if len(detection_times) else None,
        first_update_post_event=float(t[post_update][0]) if post_update.any() else None,
        first_post_event_only_support=float(t[post_support][0]) if post_support.any() else None,
        updates=int(updates.sum()), post_event_updates=int(post_update.sum()),
        updates_with_pre_event_support=int((post_update&~post_support).sum()),
        post_event_gate_open_s=exposure, time_target_status=time_status, final_in_required_band=final_band,
        sigma_initial=sigma[0].tolist(), sigma_pre_event=pre_sigma.tolist(), sigma_final=sigma[-1].tolist(),
        sigma_post_min=sigma[post].min(axis=0).tolist(), sigma_post_max=sigma[post].max(axis=0).tolist(),
        affected_sigma_decreased_from_pre_event=sigma_decreased,
        pass_ratio_event=bool(len(detection_times) and sustained and sustained['confirmation_gate_open_s']<=thresholds['max_gate_open_s']
                             and final_band and (sigma_decreased or load_case)))


def score(folder, dataset, config_path, case, thresholds):
    name = case['name']
    rows = table(folder/'trace.csv')
    gt = table(dataset/(name+'-gt.csv'))
    sim_truth = table(dataset/(name+'-sim-truth.csv'))
    t = np.array([float(r['t']) for r in rows])
    assert np.array_equal(t, [float(r['t']) for r in gt])
    assert np.array_equal(t, [float(r['t']) for r in sim_truth])
    assert np.allclose(np.diff(t), PERIOD, atol=1e-9, rtol=0)
    info = read_json(folder/'runtime.json')
    gate = np.array([r['gate_open']=='True' for r in rows])
    output = dict(name=name, data=str(dataset), trace=str(folder/'trace.csv'), runtime=info)
    if 'straight_window' in case:
        output['straight'] = score_straight(rows, gt, case['straight_window'], thresholds, 'steering_taper_s' in case)
    if config_path is not None and ('event' in case or name=='integration_cf_drop'):
        _, vehicle, changes = load_inputs(config_path)
        assert len(changes)==2 and changes[0].t==0
        before, after = changes
        event = after.t
        if 'event' in case:
            assert tuple(case['event']) == (event, after.Cf_scale, after.Cr_scale, after.m_add_kg)
        parameters = []
        for change in (before, after):
            cf = vehicle.Cf*change.Cf_scale/(vehicle.m+change.m_add_kg)
            cr = vehicle.Cr*change.Cr_scale/(vehicle.m+change.m_add_kg)
            parameters.append([cf, cr, (vehicle.lr/cf-vehicle.lf/cr)/(vehicle.lf+vehicle.lr)])
        truth = np.where((t>=event)[:, None], parameters[1], parameters[0])
        step = np.subtract(parameters[1][:2], parameters[0][:2])
        affected = step != 0
        output['event'] = dict(t=event, before=parameters[0], after=parameters[1], m_before=vehicle.m,
            m_after=vehicle.m+after.m_add_kg, Iz_plant=vehicle.Iz, rho_plant_after=vehicle.Iz/(vehicle.m+after.m_add_kg),
            rho_estimator=info['nominal']['inertia_kgm2']/info['nominal']['mass_kg'],
            at_event_ay_mps2=float(gt[np.searchsorted(t,event)]['Ego lateral acceleration']),
            before_event_ay_mps2=float(gt[np.searchsorted(t,event)-1]['Ego lateral acceleration']))
        output['methods'] = {method: score_event(rows, truth, gate, t, event, thresholds, affected, step,
                            np.array(info['initial'][method]['theta']), method, bool(after.m_add_kg)) for method in METHODS}
        output['post_event_reasons'] = {key: dict(Counter(r[key] for r, stamp in zip(rows,t) if stamp >= event))
            for key in ('native_reason','gate_reason','rls_reason','integral_reason')}
    estimated = np.array([[float(r[k]) if r[k] else np.nan for k in ('yaw','vy','ay_corr')] for r in rows])
    reference = np.array([[np.deg2rad(float(r['Ego yaw rate'])),float(r['Ego lateral velocity']),
                            float(r['Ego lateral acceleration'])] for r in gt])
    if gate.any():
        assert np.isfinite(estimated[gate]).all()
        amplitude = np.max(abs(reference[gate]),axis=0)
        rmse = np.sqrt(np.mean((estimated[gate]-reference[gate])**2,axis=0))
        output['B_gate_open_output_error'] = dict(channels=['yaw','vy','ay_corr'], rmse=rmse.tolist(),
            peak_abs_reference=amplitude.tolist(), percent_of_amplitude=(100*rmse/amplitude).tolist())
    write_json(folder/'metrics.json', output)
    return output


def freeze(output, protocol):
    sources = [Path(__file__), HERE/'protocol.json', BASELINE/'replay.py']
    sources.extend(sorted((ROOT/'script/sim').glob('*.py')))
    sources.extend(sorted((RESEARCH/'vde').rglob('*.py')))
    sources.extend(ROOT/'script/sim/configs'/name for name in (
        'vehicle-true.csv','straight.yaml','sine_sweep.yaml','sine_sweep-disturbance.csv'))
    temporal, richness = link.upstream.experimental_settings()
    snapshot = dict(files={str(p): link.sha(p) for p in sources}, protocol=protocol, rls=asdict(rls_settings()),
        integral=asdict(YawIntegralConfig()), m5_temporal=asdict(temporal), m5_richness=asdict(richness))
    write_json(output/'frozen.json',snapshot)
    return snapshot['files']


def online_stable(runtime, cases):
    for case in cases:
        if 'straight_window' not in case:
            continue
        rows = table(runtime / case['name'] / 'trace.csv')
        t = np.array([float(r['t']) for r in rows])
        mask = rows_in(t, *case['straight_window'])
        for row, keep in zip(rows, mask):
            if keep and (row['gate_open']=='True' or any(row[m+'_updated']=='True' for m in METHODS)):
                return False
        if 'steering_taper_s' in case and not all(any(row[m+'_updated']=='True' for row, keep in zip(rows,mask)
                if not keep and float(row['t'])<case['straight_window'][0]) for m in METHODS):
            return False
    rows = table(runtime/'ac06_cf10'/'trace.csv')
    return all(any(r[m+'_updated']=='True' for r in rows) for m in METHODS)


def main(output):
    output.mkdir(parents=True)
    protocol = read_json(HERE/'protocol.json')
    frozen = freeze(output, protocol)
    run_dir = output/'runs'
    profile = link.IntegratedProfile(**protocol['sensor_profile'])
    for case in protocol['cases']:
        if 'run_if' in case and not online_stable(run_dir, protocol['cases']):
            print('AC-07 deferred by predeclared runtime criterion',flush=True)
            continue
        name = case['name']
        paths = generate(output, case, protocol)
        dataset = output/'datasets'/name
        write_json(output/(name+'-generated-hashes.json'),{str(p): link.sha(p) for p in paths})
        folder = run_dir/name
        capture(folder,dataset,name,protocol['vehicle'],profile)
    name = protocol['historical_control']['name']
    dataset = LEGACY/'datasets'/name
    folder = run_dir/name
    capture(folder,dataset,name,protocol['vehicle'],profile)
    assert all(link.sha(Path(p))==h for p,h in frozen.items())
    score_existing(output)


def score_existing(output):
    snapshot = read_json(output/'frozen.json')
    protocol = snapshot['protocol']
    for filename, digest in snapshot['files'].items():
        path = Path(filename)
        if path == Path(__file__) and link.sha(path) != digest:
            # Permit scoring a previously completed capture after a scorer-only fix.
            path = output/'replay-frozen.py'
        assert link.sha(path) == digest, path
    records = []
    for case in protocol['cases']:
        name = case['name']
        folder = output/'runs'/name
        if not folder.exists() and 'run_if' in case:
            continue
        records.append((folder, output/'datasets'/name, output/'configs'/name/(name+'.yaml'), case))
    name = protocol['historical_control']['name']
    records.append((output/'runs'/name, LEGACY/'datasets'/name, LEGACY/'configs'/(name+'.yaml'), dict(name=name)))
    for folder, dataset, _, case in records:
        info = read_json(folder/'runtime.json')
        assert link.sha(folder/'trace.csv') == info['trace_sha256']
        assert link.sha(dataset/(case['name']+'-ego.csv')) == info['ego_sha256']
    # All estimation records are closed before the first scoring read.
    results = [score(*record, protocol['thresholds']) for record in records]
    write_json(output/'summary.json',dict(capture_closed_before_scoring=True, results=results))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--score-existing', action='store_true')
    args = parser.parse_args()
    (score_existing if args.score_existing else main)(args.output.resolve())
