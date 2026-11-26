"""Capture an independent matched 54 km/h pair using the frozen narrow-fit path."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
GRID = HERE.parent/'2026-11-24-member-b-slow-motion-grid-excitation'
GRID_RUN = GRID/'run-verified'
STRESS = HERE.parent/'2026-11-24-member-b-slow-motion-stress'/'run-verified'
sys.path.insert(0, str(GRID))
from capture_grid import SOURCE as EARLY_RUN, REGIME, configuration as grid_configuration, make_case, paired, prior
from run_stress import verify_sizes_and_hashes, worker


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    for path, name in ((GRID_RUN, 'anchors'), (STRESS, 'stress_anchors')):
        assert all(prior.link.sha(path/file) == h for file, h in plan[name].items())
    grid_plan, early = grid_configuration()
    return plan, grid_plan, early


def capture(root, plan):
    root.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    files = prior.read_json(GRID_RUN/'replay-frozen.json')['files']
    files.update({str(p): prior.link.sha(p) for p in (Path(__file__), HERE/'protocol.json')})
    assert all(prior.link.sha(Path(f)) == h for f, h in files.items())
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
    plan, _, (_, _, base) = configuration()
    root = args.output.resolve()
    if args.case is None:
        capture(root, plan)
    else:
        experiment = dict(base[6], duration_s=plan['duration_s'], bank_knots_s_deg=plan['bank_knots_s_deg'])
        case = next(c for c in plan['cases'] if c['name'] == args.case)
        make_case(root, case, plan, experiment)
        worker(root/case['name'])
