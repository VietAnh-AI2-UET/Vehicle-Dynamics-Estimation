"""Attach a separate noisy road-normal measurement at M10's sensor boundary."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
from dataclasses import replace
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

import numpy as np

HERE = Path(__file__).resolve().parent
CONFIRM = HERE.parent/'2026-11-23-member-b-ac07-nominal-confirm'
sys.path.insert(0,str(CONFIRM))
import capture_new


earlier, prior, paired = capture_new.earlier, capture_new.prior, capture_new.paired
joint = capture_new.joint


def guard_ax_output(factory, unavailable, records):
    """Fail closed on a rejected longitudinal point at the diagnostic export boundary."""
    def construct(value,quality,reason,target,source,information,expiry,variance,evidence):
        try:
            return factory(value,quality,reason,target,source,information,expiry,variance,evidence)
        except ValueError:
            tag = 'consumer:integrated_B/ax_bias_and_corrected_longitudinal_acceleration_output'
            if not evidence or evidence[-1]!=tag:
                raise
            fields = dict(target_t=target,source_t=source,information_t=information,valid_until_t=expiry,
                          reason=reason,quality=quality,variance=variance)
            records.append(fields)
            return unavailable(target,'diagnostic_longitudinal_output_rejected_original_channel_contract')
    return construct


def expanded_conditions(points, case, protocol):
    if case['bank']=='flat':
        return points
    grid = np.arange(0,round(protocol['duration_s']/protocol['bank_step_s'])+1)*protocol['bank_step_s']
    ticks = sorted({round(x/prior.PERIOD) for x in grid} | {round(p.t/prior.PERIOD) for p in points})
    times = np.array(ticks)*prior.PERIOD
    angle = np.interp(times,*np.asarray(protocol['bank_knots_s_deg']).T)
    indices = np.searchsorted([p.t for p in points],times+1e-9,side='right')-1
    return [replace(points[int(i)],t=float(t),bank_deg=float(b)) for i,t,b in zip(indices,times,angle)]


def write_sensor(destination, states, conditions, case, protocol):
    p = protocol['tilt_sensor']
    rng = np.random.default_rng(np.random.SeedSequence([case['seed'],p['seed_tag']]))
    spacing = round(p['period_s']/prior.PERIOD)
    with destination.open('x',encoding='utf-8',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(('sensor_clock','capture_clock','epoch','source_t','arrive_t','valid_until_t','angle_rad','sigma_rad'))
        sigma = np.deg2rad(p['angle_sigma_deg'])
        for i in range(0,len(states),spacing):
            t = round(states[i].t,2)
            signal = conditions[i].bank + rng.normal(0.,sigma)
            if case['bank']=='transition' and p['dropout_transition_s'][0]<=t<p['dropout_transition_s'][1]:
                continue
            writer.writerow((p['camera_clock'],p['capture_clock'],0,t,round(t+p['delay_s'],2),
                             round(t+p['max_age_s'],2),float(signal),float(sigma)))


def run_arm(output,seed):
    protocol = prior.read_json(HERE/'protocol.json')
    case = next(x for x in protocol['cases'] if x['seed']==seed)
    old,group,steer,base,scenario = earlier.capture_plan()
    plant_case = dict(scenario,seed=seed,duration_s=protocol['duration_s'],
                      event=[case['load_at_s'],*scenario['event'][1:]])
    folder = output/f'seed-{seed}'
    original_simulate = prior.m10.simulate

    def simulate(cfg,vehicle,points):
        active = expanded_conditions(points,case,protocol)
        states,conditions = original_simulate(cfg,vehicle,active)
        write_sensor(folder/'road-tilt-observations.csv',states,conditions,case,protocol)
        return states,conditions

    with patch.object(prior.m10,'simulate',simulate):
        config,data,source,baseline = capture_in_arm(
            folder,plant_case,protocol['plant_policy'],base,steer,group,old['reference_steer_duration_s'])
    experimental = folder/'experimental'
    capture_new.previous_learner.replay(source,baseline,experimental,old)
    sensor = folder/'road-tilt-observations.csv'
    prior.write_json(folder/'sealed-acquisition.json',dict(paths=list(map(str,[config,data,source,baseline,experimental,sensor])),
        sensor_sha256=prior.link.sha(sensor),estimate_sha256=prior.link.sha(experimental/'trace.csv')))


def capture_in_arm(folder,case,policy,base,steer,group,reference_duration):
    import vde.integrated_state_b as b_output
    rejected = []
    driver = earlier.long.duration_bound_driver(prior.m10.driver_input,reference_duration)
    export = guard_ax_output(b_output.SimulationChannel,b_output.unavailable,rejected)
    with patch.object(prior.m10,'driver_input',driver), patch.object(b_output,'SimulationChannel',export):
        config,data,source = joint.generate(folder,case,base,steer,policy)
    prior.write_json(folder/'ax-output-guard.json',rejected)
    baseline = folder/'joint'
    joint.replay(baseline,source,group)
    return config,data,source,baseline


def start(output):
    output.mkdir(parents=True)
    protocol = prior.read_json(HERE/'protocol.json')
    before = paired.workspace_snapshot()
    files = [Path(__file__),HERE/'protocol.json',Path(capture_new.__file__),Path(earlier.__file__),
             earlier.HERE/'protocol.json',joint.HERE/'run_study.py',paired.PREVIOUS/'protocol.json',
             paired.PREVIOUS/'replay.py']
    files.extend(sorted((prior.ROOT/'script/sim').glob('*.py')))
    digests = {str(p):prior.link.sha(p) for p in files}
    prior.write_json(output/'acquisition-frozen.json',dict(protocol=protocol,files=digests))
    with ThreadPoolExecutor(max_workers=4) as pool:
        futures = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                   '--output',str(output),'--seed',str(c['seed'])],check=True):c['seed'] for c in protocol['cases']}
        for result in as_completed(futures):
            result.result()
            print('Sealed independent sensor and baseline',futures[result],flush=True)
    assert paired.workspace_snapshot()==before
    assert all(prior.link.sha(Path(path))==digest for path,digest in digests.items())


if __name__=='__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seed',type=int)
    args = parser.parse_args()
    if args.seed is None:
        start(args.output.resolve())
    else:
        run_arm(args.output.resolve(),args.seed)
