"""Generate new paired M10 runs using the existing sealed capture path."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
CAUSAL = HERE.parent / '2026-11-23-member-b-ac07-causal-region'
sys.path.insert(0, str(CAUSAL))

from capture_region import arms, arm_path, earlier, joint, paired, prior, run_arm


def protocol():
    local = prior.read_json(HERE / 'protocol.json')
    inherited = prior.read_json((HERE / local['causal_protocol']).resolve())
    return dict(inherited, **local)


def start(output):
    output.mkdir(parents=True)
    plan = protocol()
    before = paired.workspace_snapshot()
    source_tilt = CAUSAL.parent / '2026-11-23-member-b-ac07-independent-tilt'
    source_plan, *_ = earlier.capture_plan()
    files = [Path(__file__), HERE / 'protocol.json', CAUSAL / 'protocol.json',
             CAUSAL / 'capture_region.py', source_tilt / 'acquire.py', Path(earlier.__file__),
             Path(earlier.long.__file__), Path(joint.__file__), Path(paired.__file__),
             Path(prior.__file__), earlier.HERE / 'protocol.json', paired.PREVIOUS / 'protocol.json']
    files.extend((earlier.HERE / source_plan[key]).resolve() for key in ('group_protocol','steering_protocol'))
    files.extend(sorted((prior.ROOT / 'script/sim').glob('*.py')))
    hashes = {str(path): prior.link.sha(path) for path in files}
    prior.write_json(output / 'capture-frozen.json', dict(protocol=plan, files=hashes, workspace=before))
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
            '--output', str(output), '--seed', str(case['seed']), '--policy', policy], check=True):
            (case['seed'], policy) for case, policy in arms(plan)}
        for task in as_completed(jobs):
            task.result()
            print('Captured paired M10 arm', *jobs[task], flush=True)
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
        start(output)
    else:
        p = protocol()
        run_arm(output, next(c for c in p['cases'] if c['seed'] == args.seed), p, args.policy)
