"""Generate new M10 data and capture the unchanged B/M5 and isolated baselines."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
TILT = HERE.parent / '2026-11-23-member-b-ac07-independent-tilt'
sys.path.insert(0, str(TILT))
from acquire import earlier, expanded_conditions, guard_ax_output, joint, paired, prior, write_sensor


def arms(protocol):
    for case in protocol['cases']:
        yield case, 'fixed_iz_over_mass'
        if case.get('fixed_Iz_control'):
            yield case, 'fixed_iz'


def arm_path(root, seed, policy):
    return root / f'seed-{seed}' / policy


def run_arm(output, case, protocol, policy):
    import vde.integrated_state_b as b_output

    old, _, steer, base, scenario = earlier.capture_plan()
    plant = {**scenario, 'seed': case['seed'], 'duration_s': protocol['duration_s'],
             'event': [case['load_at_s'], *scenario['event'][1:]]}
    speed = case['speed_kmh']
    base['common_maneuver'] = dict(base['common_maneuver'], v_start_kmh=speed, v_end_kmh=speed)
    folder = arm_path(output, case['seed'], policy)
    previous_simulate = prior.m10.simulate
    driver = earlier.long.duration_bound_driver(prior.m10.driver_input, old['reference_steer_duration_s'])
    sensor = folder / 'road-tilt-observations.csv'

    def simulate(config, vehicle, points):
        states, conditions = previous_simulate(config, vehicle, expanded_conditions(points, case, protocol))
        write_sensor(sensor, states, conditions, case, protocol)
        return states, conditions

    guarded = []
    export = guard_ax_output(b_output.SimulationChannel, b_output.unavailable, guarded)
    with (patch.object(prior.m10, 'simulate', simulate), patch.object(prior.m10, 'driver_input', driver),
          patch.object(b_output, 'SimulationChannel', export)):
        config, data, source = joint.generate(folder, plant, base, steer, policy)
    prior.write_json(folder / 'ax-output-guard.json', guarded)
    runtime = prior.read_json(source / 'runtime.json')
    prior.write_json(folder / 'capture-seal.json', dict(config=str(config), data=str(data), source=str(source),
        sensor=str(sensor), files={str(p): prior.link.sha(p) for p in
            (sensor, source / 'trace.csv', source / 'packets.jsonl.gz', source / 'runtime.json')},
        frames=runtime['counts']['frames'], case=case, policy=policy))


def main(output):
    output.mkdir(parents=True)
    protocol = prior.read_json(HERE / 'protocol.json')
    before = paired.workspace_snapshot()
    files = [Path(__file__), HERE / 'protocol.json', TILT / 'acquire.py',
             Path(earlier.__file__), Path(earlier.long.__file__), Path(joint.__file__),
             Path(paired.__file__), Path(prior.__file__), earlier.HERE / 'protocol.json',
             paired.PREVIOUS / 'protocol.json']
    old, *_ = earlier.capture_plan()
    files.extend((earlier.HERE / old[key]).resolve() for key in ('group_protocol', 'steering_protocol'))
    files.extend(sorted((prior.ROOT / 'script/sim').glob('*.py')))
    hashes = {str(path): prior.link.sha(path) for path in files}
    prior.write_json(output / 'capture-frozen.json', dict(protocol=protocol, files=hashes, workspace=before))
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
            '--output', str(output), '--seed', str(case['seed']), '--policy', policy], check=True):
            (case['seed'], policy) for case, policy in arms(protocol)}
        for task in as_completed(jobs):
            task.result()
            print('Captured', *jobs[task], flush=True)
    assert before == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p)) == digest for p, digest in hashes.items())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--policy')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.seed is None:
        main(output)
    else:
        p = prior.read_json(HERE / 'protocol.json')
        run_arm(output, next(c for c in p['cases'] if c['seed'] == args.seed), p, args.policy)
