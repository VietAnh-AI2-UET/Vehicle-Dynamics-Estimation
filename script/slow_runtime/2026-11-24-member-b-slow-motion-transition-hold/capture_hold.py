"""Capture another independent M10 pair at a new load phase."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
WITNESS = HERE.parent/'2026-11-24-member-b-slow-motion-edge-witness'
ANCHOR = WITNESS/'run-verified'
sys.path.insert(0, str(WITNESS))
from capture_witness import EARLY_RUN, REGIME, configuration as witness_configuration, make_case, paired, prior
from run_stress import verify_sizes_and_hashes, worker


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    assert all(prior.link.sha(ANCHOR/name) == digest for name, digest in plan['anchors'].items())
    edge_plan, grid_plan, early = witness_configuration()
    return plan, edge_plan, grid_plan, early


def capture(root, plan):
    root.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    files = prior.read_json(ANCHOR/'replay-frozen.json')['files']
    files.update({str(p): prior.link.sha(p) for p in (Path(__file__), HERE/'protocol.json')})
    assert all(prior.link.sha(Path(p)) == h for p, h in files.items())
    names = [case['name'] for case in plan['cases']]
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                    '--output', str(root), '--case', name], check=True): name for name in names}
        for job in as_completed(jobs):
            job.result()
            print('Sealed independent M10', jobs[job], flush=True)
    assert snapshot == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(f)) == h for f, h in files.items())
    prior.write_json(root/'capture-frozen.json', dict(workspace=snapshot, protocol=plan, files=files,
                     source_seals=verify_sizes_and_hashes(root, names)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    plan, _, _, (_, _, base) = configuration()
    if args.case is None:
        capture(args.output.resolve(), plan)
    else:
        experiment = dict(base[6], duration_s=plan['duration_s'], bank_knots_s_deg=plan['bank_knots_s_deg'])
        case = next(c for c in plan['cases'] if c['name'] == args.case)
        make_case(args.output.resolve(), case, plan, experiment)
        worker(args.output.resolve()/case['name'])
