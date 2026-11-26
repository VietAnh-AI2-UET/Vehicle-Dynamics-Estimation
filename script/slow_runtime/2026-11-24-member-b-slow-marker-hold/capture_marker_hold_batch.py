"""Capture new M10 seeds with the inherited nominal B/M5 runner."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
CAUSAL = HERE.parent / '2026-11-24-member-b-slow-causal-marker'
sys.path.insert(0, str(CAUSAL))
from capture_marker_study import ac06_plan, long_case, paired, prior, short_case

PROTOCOL = HERE / 'protocol.json'
ARCHIVED = CAUSAL / 'run-verified'


def plan():
    protocol = prior.read_json(PROTOCOL)
    assert prior.link.sha(ARCHIVED / 'verification-seal.json') == protocol['archived_verification_sha256'].lower()
    return protocol


def capture(output):
    output.mkdir(parents=True, exist_ok=False)
    start = paired.workspace_snapshot()
    specs = plan()['fresh']
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs = [pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__)),
                 '--output', str(output), '--case', spec['name']], check=True) for spec in specs]
        for job in jobs:
            job.result()
    assert start == paired.workspace_snapshot()
    prior.write_json(output / 'sealed.json', dict(
        workspace=start, protocol_sha256=prior.link.sha(PROTOCOL),
        script_sha256=prior.link.sha(Path(__file__)),
        source_hashes={spec['name']: prior.link.sha(output / spec['name'] / 'capture-seal.json') for spec in specs}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    if args.case:
        spec = next(item for item in plan()['fresh'] if item['name'] == args.case)
        if spec['family'] == 'short':
            short_case(args.output.resolve(), spec)
        else:
            long_case(args.output.resolve(), spec, ac06_plan())
        print('Captured', args.case, flush=True)
    else:
        capture(args.output.resolve())
