"""Capture fresh paired M10 runs and exact replays of the AC-05/06 regression inputs."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
PROFILE = HERE.parent / '2026-11-23-member-b-ac07-inertia-profile'
sys.path.insert(0, str(PROFILE))

from capture_profile import CAUSAL, arm_path, arms, earlier, joint, paired, prior, protocol as profile_protocol, run_arm
from capture_region import guard_ax_output, write_sensor


def plans():
    definition = prior.read_json(HERE/'protocol.json')
    experiment = profile_protocol()
    experiment.update(duration_s=definition['scenario_duration_s'], cases=definition['cases'],
                      bank_knots_s_deg=definition['bank_knots_s_deg'])
    experiment['tilt_sensor']['dropout_transition_s'] = definition['transition_dropout_s']
    baseline = prior.read_json(paired.PREVIOUS/'protocol.json')
    return definition, experiment, baseline


def regression(root, name, experiment, baseline):
    import vde.integrated_state_b as b_output

    spec = next(c for c in baseline['cases'] if c['name'] == name)
    folder = root/'controls'/name
    folder.mkdir(parents=True)
    sensor = folder/'road-tilt-observations.csv'
    simulate = prior.m10.simulate

    def with_sensor(config, vehicle, points):
        states, conditions = simulate(config, vehicle, points)
        write_sensor(sensor, states, conditions, dict(spec, bank='flat'), experiment)
        return states, conditions

    with patch.object(prior.m10, 'simulate', with_sensor):
        prior.generate(folder, spec, baseline)
    source = folder/'source'
    data = folder/'datasets'/name
    config = folder/'configs'/name/(name+'.yaml')
    guards = []
    export = guard_ax_output(b_output.SimulationChannel, b_output.unavailable, guards)
    with patch.object(b_output, 'SimulationChannel', export):
        runtime = prior.capture(source, data, name, baseline['vehicle'],
                                prior.link.IntegratedProfile(**baseline['sensor_profile']))
    previous = prior.read_json(paired.PREVIOUS/'run-verified'/'runs'/name/'runtime.json')
    assert all(runtime[key] == previous[key] for key in ('ego_sha256','trace_sha256'))
    prior.write_json(folder/'ax-output-guard.json', guards)
    files = (sensor, source/'trace.csv', source/'packets.jsonl.gz', source/'runtime.json')
    prior.write_json(folder/'capture-seal.json', dict(config=str(config), data=str(data), source=str(source),
        sensor=str(sensor), files={str(p):prior.link.sha(p) for p in files},
        frames=runtime['counts']['frames'], exact_baseline_input=True))


def work_items(root, definition, experiment):
    return [(c,p,arm_path(root,c['seed'],p)) for c,p in arms(experiment)] + [
        (name,'regression',root/'controls'/name) for name in definition['regression_cases']]


def start(root):
    root.mkdir(parents=True)
    definition, experiment, baseline = plans()
    before = paired.workspace_snapshot()
    source_tilt = CAUSAL.parent/'2026-11-23-member-b-ac07-independent-tilt'
    original, *_ = earlier.capture_plan()
    calibrated = (HERE/definition['calibration']).resolve()
    assert prior.link.sha(calibrated) == definition['calibration_sha256']
    files = [HERE/'protocol.json', Path(__file__), PROFILE/'protocol.json', PROFILE/'capture_profile.py',
        CAUSAL/'protocol.json', CAUSAL/'capture_region.py', source_tilt/'acquire.py', Path(earlier.__file__),
        Path(earlier.long.__file__), Path(joint.__file__), Path(paired.__file__), Path(prior.__file__),
        earlier.HERE/'protocol.json', paired.PREVIOUS/'protocol.json', calibrated]
    files.extend((earlier.HERE/original[key]).resolve() for key in ('group_protocol','steering_protocol'))
    files.extend(sorted((prior.ROOT/'script/sim').glob('*.py')))
    files.extend(paired.PREVIOUS/'run-verified'/'runs'/name/'runtime.json' for name in definition['regression_cases'])
    hashes = {str(p):prior.link.sha(p) for p in files}
    prior.write_json(root/'capture-frozen.json', dict(definition=definition, experiment=experiment,
        files=hashes, workspace=before))
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {}
        for c,p,_ in work_items(root,definition,experiment):
            command = [sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),'--output',str(root)]
            tag = ['--regression',c] if p=='regression' else ['--seed',str(c['seed']),'--policy',p]
            jobs[pool.submit(subprocess.run,command+tag,check=True)] = tag
        for job in as_completed(jobs):
            job.result()
            print('Captured', *jobs[job], flush=True)
    assert before == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p)) == h for p,h in hashes.items())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--policy')
    parser.add_argument('--regression')
    args = parser.parse_args()
    root = args.output.resolve()
    if args.regression or args.seed:
        _, experiment, baseline = plans()
        if args.regression:
            regression(root,args.regression,experiment,baseline)
        else:
            run_arm(root,next(c for c in experiment['cases'] if c['seed']==args.seed),experiment,args.policy)
    else:
        start(root)
