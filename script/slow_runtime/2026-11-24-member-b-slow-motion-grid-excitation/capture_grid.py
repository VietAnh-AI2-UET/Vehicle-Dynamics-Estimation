"""Capture a fixed-inertia M10 pair with only a scheduled steering difference."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from math import cos, pi
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
EARLY = HERE.parent/'2026-11-24-member-b-slow-motion-early-check'
SOURCE = EARLY/'run-verified'
sys.path.insert(0, str(EARLY))
from capture_early import ARCHIVE as REGIME, configuration as early_configuration, make_case, paired, prior
from capture_stress import capture_region
from run_stress import verify_sizes_and_hashes, worker


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    assert all(prior.link.sha(SOURCE/name) == digest for name, digest in plan['anchors'].items())
    return plan, early_configuration()


def envelope(t, start, spec):
    elapsed = t-start-spec['start_after_load_s']
    distance = min(elapsed, spec['duration_s']-elapsed)
    if distance <= 0.:
        return 0.
    return .5*(1.-cos(pi*min(distance/spec['taper_s'], 1.)))


def capture_case(root, plan, case, experiment):
    base = capture_region.joint.base
    original = base.multisine_command

    def command(steering, t, amplitude, profile):
        weight = envelope(t, plan['load_at_s'], plan['maneuver']) if case['boost'] else 0.
        if weight:
            shares = [x+weight*d for x, d in zip(profile['amplitude_shares'],
                      plan['maneuver']['added_amplitude_shares'], strict=True)]
            return original(steering, t, amplitude, dict(profile, amplitude_shares=shares))
        return original(steering, t, amplitude, profile)

    with patch.object(base, 'multisine_command', command):
        make_case(root, case, plan, experiment)
    worker(root/case['name'])


def run(root, plan):
    root.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    files = prior.read_json(SOURCE/'experiment-frozen.json')['files']
    files.update({str(p): prior.link.sha(p) for p in (Path(__file__), HERE/'protocol.json')})
    assert all(prior.link.sha(Path(f)) == h for f, h in files.items())
    names = [case['name'] for case in plan['cases']]
    with ThreadPoolExecutor(max_workers=2) as pool:
        tasks = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                     '--output', str(root), '--case', name], check=True): name for name in names}
        for task in as_completed(tasks):
            task.result()
            print('Sealed M10 capture and frozen narrow scan', tasks[task], flush=True)
    assert snapshot == paired.workspace_snapshot()
    assert all(prior.link.sha(Path(f)) == h for f, h in files.items())
    prior.write_json(root/'capture-frozen.json', dict(workspace=snapshot, protocol=plan, files=files,
                     source_seals=verify_sizes_and_hashes(root, names)))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    plan, (_, _, base) = configuration()
    if args.case is None:
        run(args.output.resolve(), plan)
    else:
        experiment = dict(base[6], duration_s=plan['duration_s'], bank_knots_s_deg=plan['bank_knots_s_deg'])
        case = next(c for c in plan['cases'] if c['name'] == args.case)
        capture_case(args.output.resolve(), plan, case, experiment)
