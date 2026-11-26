"""Generate the pre-registered independent M10 Cf and load cases."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
OLD = HERE.parent / '2026-11-24-member-b-slow-marker-hold'
sys.path.insert(0, str(OLD))
import capture_marker_hold_batch as previous
from capture_ac06 import short_case
from capture_transition_rls import capture_case

prior = previous.prior
PROTOCOL = HERE / 'protocol.json'
ARCHIVE = OLD / 'run-verified'


def plan():
    protocol = prior.read_json(PROTOCOL)
    assert all(prior.link.sha(ARCHIVE / name) == digest for name, digest in protocol['archive'].items())
    return protocol


def capture_one(output, spec):
    if spec['criterion'] == 'ac06':
        if spec['family'] == 'short':
            short_case(output, spec)
        else:
            previous.long_case(output, spec, previous.ac06_plan())
    else:
        t, cf, cr, mass = spec['event']
        assert cf == cr == 1 and mass == 300
        knots = previous.ac06_plan()['bank_knots_s_deg'] + [[195, 0]]
        shape = dict(duration_s=spec['duration_s'], load_at_s=t, speed_kmh=54, bank_knots_s_deg=knots)
        case = dict(name=spec['name'], seed=spec['seed'], rho_after_m2=spec['rho_after_m2'], tilt='clean')
        capture_case(output, shape, case, False)
    print('Captured', spec['name'], flush=True)


def capture(output):
    output.mkdir(parents=True, exist_ok=False)
    snapshot = previous.paired.workspace_snapshot()
    specs = plan()['fresh']
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
                 '--output', str(output), '--case', spec['name']], check=True) for spec in specs]
        for job in jobs:
            job.result()
    assert snapshot == previous.paired.workspace_snapshot()
    prior.write_json(output / 'capture-sealed.json', dict(
        workspace=snapshot, protocol_sha256=prior.link.sha(PROTOCOL), script_sha256=prior.link.sha(Path(__file__)),
        captures={spec['name']: prior.link.sha(output / spec['name'] / 'capture-seal.json') for spec in specs}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    if args.case:
        capture_one(args.output.resolve(), next(spec for spec in plan()['fresh'] if spec['name'] == args.case))
    else:
        capture(args.output.resolve())
