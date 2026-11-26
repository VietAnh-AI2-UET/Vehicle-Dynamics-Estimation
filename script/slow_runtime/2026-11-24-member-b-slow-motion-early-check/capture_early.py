"""Capture only the fresh pair, using the previous sealed M10 pipeline."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
REGIME = HERE.parent/'2026-11-24-member-b-slow-motion-regime-check'
ARCHIVE = REGIME/'run-verified'
sys.path.insert(0, str(REGIME))
from capture_regime import configuration as previous_configuration, make_case, paired, prior, verify_sizes_and_hashes, worker


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    assert all(prior.link.sha(ARCHIVE/name) == digest for name, digest in plan['anchors'].items())
    _, _, original, base = previous_configuration()
    return plan, original, base


def capture(root, plan):
    root.mkdir(parents=True)
    workspace = paired.workspace_snapshot()
    files = prior.read_json(ARCHIVE/'experiment-frozen.json')['files']
    files.update({str(p): prior.link.sha(p) for p in (Path(__file__), HERE/'protocol.json')})
    assert all(prior.link.sha(Path(path)) == sha for path, sha in files.items())
    names = [case['name'] for case in plan['cases']]
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                    '--output', str(root), '--case', name], check=True): name for name in names}
        for job in as_completed(jobs):
            job.result()
            print('Sealed', jobs[job], flush=True)
    assert workspace == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(path)) == sha for path, sha in files.items())
    prior.write_json(root/'capture-frozen.json', dict(workspace=workspace, protocol=plan, files=files,
                                                    source_seals=verify_sizes_and_hashes(root, names)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    plan, _, base = configuration()
    root = args.output.resolve()
    if args.case is None:
        capture(root, plan)
    else:
        experiment = dict(base[6], duration_s=plan['duration_s'], bank_knots_s_deg=plan['bank_knots_s_deg'])
        case = next(c for c in plan['cases'] if c['name'] == args.case)
        make_case(root, case, plan, experiment)
        worker(root/args.case)
