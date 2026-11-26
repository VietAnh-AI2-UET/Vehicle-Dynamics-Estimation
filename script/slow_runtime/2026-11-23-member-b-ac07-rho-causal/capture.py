"""Fresh paired simulation and fixed-inertia B/M5/M6 capture for the causal study."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import importlib.util
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
LONG = HERE.parent / '2026-11-23-member-b-ac07-long'
spec = importlib.util.spec_from_file_location('long_ac07', LONG / 'run_long.py')
long = importlib.util.module_from_spec(spec)
spec.loader.exec_module(long)
joint, paired, prior = long.joint, long.paired, long.prior


def capture_plan():
    protocol = prior.read_json(HERE / 'protocol.json')
    group_path = (HERE / protocol['group_protocol']).resolve()
    steer_path = (HERE / protocol['steering_protocol']).resolve()
    group = prior.read_json(group_path)
    maneuver = prior.read_json(steer_path)['maneuvers']['multisine']
    base = prior.read_json(paired.PREVIOUS / 'protocol.json')
    case = next(record for record in base['cases'] if record['name'] == group['case'])
    return protocol, group, maneuver, base, case


def run_arm(output, seed, policy):
    protocol, group, steer, base, case = capture_plan()
    details = next(record for record in protocol['cases'] if record['seed'] == seed)
    event = [details['load_at_s'], *case['event'][1:]]
    test = dict(case, seed=seed, event=event, duration_s=protocol['duration_s'])
    paths = long.capture_arm(output, test, policy, base, steer, group, protocol['reference_steer_duration_s'])
    cfg, data, source, baseline = paths
    prior.write_json(output / f'seed-{seed}' / policy / 'sealed.json',
                     dict(paths=list(map(str, paths)),
                          ego=prior.link.sha(data / (case['name'] + '-ego.csv')),
                          source_trace=prior.link.sha(source / 'trace.csv'),
                          baseline_trace=prior.link.sha(baseline / 'trace.csv')))


def start(output):
    output.mkdir(parents=True)
    protocol, _, _, _, _ = capture_plan()
    files = [Path(__file__), HERE / 'protocol.json', LONG / 'run_long.py', joint.HERE / 'run_study.py',
             (HERE / protocol['group_protocol']).resolve(), (HERE / protocol['steering_protocol']).resolve(),
             paired.PREVIOUS / 'protocol.json', paired.PREVIOUS / 'replay.py']
    files.extend(sorted((prior.ROOT / 'script/sim').glob('*.py')))
    frozen = {str(path): prior.link.sha(path) for path in files}
    before = paired.workspace_snapshot()
    prior.write_json(output / 'capture-frozen.json', dict(protocol=protocol, hashes=frozen))
    with ThreadPoolExecutor(max_workers=4) as pool:
        futures = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
            '--output', str(output), '--seed', str(case['seed']), '--policy', policy], check=True):
            (case['seed'], policy) for case in protocol['cases'] for policy in protocol['plant_policies']}
        for future in as_completed(futures):
            future.result()
            print('Sealed', *futures[future], flush=True)
    assert before == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(path)) == h for path, h in frozen.items())


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--policy')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.seed is None:
        start(output)
    else:
        run_arm(output, args.seed, args.policy)
