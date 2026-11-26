"""Generate the frozen new AC-07 set and the unchanged baseline trajectories."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import importlib.util
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent / '2026-11-23-member-b-ac07-rho-causal'
sys.path.insert(0, str(PREVIOUS))
import capture as earlier
import learner as previous_learner

joint, paired, prior = earlier.joint, earlier.paired, earlier.prior


def run_arm(output, seed, policy):
    protocol = prior.read_json(HERE / 'protocol.json')
    old, group, steer, base, case = earlier.capture_plan()
    schedule = next(c for c in protocol['cases'] if c['seed'] == seed)
    test = dict(case, seed=seed, event=[schedule['load_at_s'], *case['event'][1:]],
                duration_s=protocol['duration_s'])
    config, data, source, baseline = earlier.long.capture_arm(
        output, test, policy, base, steer, group, old['reference_steer_duration_s'])
    experimental = baseline.parent / 'experimental'
    previous_learner.replay(source, baseline, experimental, old)
    prior.write_json(baseline.parent / 'sealed.json', dict(paths=list(map(str, [config, data, source, baseline, experimental])),
        source_trace=prior.link.sha(source / 'trace.csv'), causal_trace=prior.link.sha(experimental / 'trace.csv')))


def start(output):
    output.mkdir(parents=True)
    before = paired.workspace_snapshot()
    protocol = prior.read_json(HERE / 'protocol.json')
    files = [Path(__file__), HERE / 'protocol.json', PREVIOUS / 'capture.py', PREVIOUS / 'learner.py',
             PREVIOUS / 'protocol.json', joint.HERE / 'run_study.py', paired.PREVIOUS / 'replay.py',
             paired.PREVIOUS / 'protocol.json', earlier.LONG / 'run_long.py']
    files.extend(sorted((prior.ROOT / 'script/sim').glob('*.py')))
    freeze = {str(p): prior.link.sha(p) for p in files}
    prior.write_json(output / 'capture-frozen.json', dict(protocol=protocol, hashes=freeze))
    with ThreadPoolExecutor(max_workers=4) as pool:
        tasks = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
                    '--output', str(output), '--seed', str(c['seed']), '--policy', p], check=True): (c['seed'], p)
                 for c in protocol['cases'] for p in protocol['plant_policies']}
        for f in as_completed(tasks):
            f.result()
            print('Baseline sealed', *tasks[f], flush=True)
    assert all(prior.link.sha(Path(path)) == h for path, h in freeze.items())
    assert paired.workspace_snapshot() == before


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--seed', type=int)
    parser.add_argument('--policy')
    args = parser.parse_args()
    if args.seed is None:
        start(args.output.resolve())
    else:
        run_arm(args.output.resolve(), args.seed, args.policy)
