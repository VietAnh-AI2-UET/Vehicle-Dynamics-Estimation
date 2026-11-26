"""Seal the immutable authorization path and the separate widened scans."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_grid import HERE, REGIME, SOURCE, configuration, paired, prior, verify_sizes_and_hashes
import confirm
from early import EarlyConfirmation
import grid_analysis
from reconstruct import reconstruct
from run_m6 import calibration_data
from validation import load


def tasks(root, plan):
    return ([('fresh', c['name'], root/c['name']) for c in plan['cases']] +
            [('archive', name, SOURCE/name) for name in plan['archive_arms']])


def check_hashes(entries):
    assert all(prior.link.sha(Path(p)) == h for p, h in entries.items())


def worker(root, index):
    plan, (early, original, base) = configuration()
    short, _, _, previous, stress, profile, experiment, motion = base
    group, name, source = tasks(root, plan)[index]
    conf = previous['validation']
    cal = calibration_data(profile)
    destination = root/'diagnostic'/group/name
    if group == 'fresh':
        authorization = root/'replay'/name
        limits = prior.read_json(original[3])['short']['limits']
        veto = prior.read_json(REGIME/'change-calibration.json')['cutoff']
        multiplier = prior.read_json(SOURCE/'early-calibration.json')['multiplier']
        builder = lambda cfg, bound: EarlyConfirmation(cfg, bound, short['short_validation_s'], veto,
                                                        early['early'], multiplier)
        with (prior.estimation_guard(), patch.object(confirm, 'Confirmation', builder)):
            nominal, frames = load(source, experiment, conf)
            confirm.replay(authorization, frames, nominal, experiment, conf, stress['guard'], cal,
                           limits, motion['warmup_s'])
            sealed = reconstruct(authorization, source, nominal)
            prior.write_json(authorization/'parameters-sealed.json', sealed)
    else:
        authorization = SOURCE/'fresh'/name/'early'
        sealed = prior.read_json(SOURCE/'all-predictions-sealed.json')[str(authorization)]
        check_hashes(sealed['hashes'])

    analysis = grid_analysis.run(source, authorization, destination, experiment, cal, stress['guard'],
                                 plan['diagnostic_grid'])
    check_hashes(sealed['hashes'])
    prior.write_json(destination/'item-sealed.json', dict(authorization=sealed, diagnostic=analysis))


def run(root):
    plan, _ = configuration()
    captured = prior.read_json(root/'capture-frozen.json')
    snapshot = paired.workspace_snapshot()
    assert captured['protocol'] == plan and captured['workspace'] == snapshot
    files = dict(captured['files'])
    files.update({str(f): prior.link.sha(f) for f in (Path(__file__), Path(grid_analysis.__file__))})
    check_hashes(files)
    names = [c['name'] for c in plan['cases']]
    assert captured['source_seals'] == verify_sizes_and_hashes(root, names)
    assert prior.read_json(SOURCE/'capture-frozen.json')['source_seals'] == verify_sizes_and_hashes(
        SOURCE, plan['archive_arms'])
    prior.write_json(root/'replay-frozen.json', dict(files=files, workspace=snapshot, protocol=plan))
    entries = tasks(root, plan)
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run, [sys.executable, '-B', '-X', 'utf8', str(Path(__file__).resolve()),
                '--output', str(root), '--index', str(i)], check=True): (group, name)
                for i, (group, name, _) in enumerate(entries)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed authorization, then diagnostic', *jobs[job], flush=True)
    seals = {f'{group}/{name}': prior.read_json(root/'diagnostic'/group/name/'item-sealed.json')
             for group, name, _ in entries}
    for arm in seals.values():
        for branch in arm.values():
            check_hashes(branch['hashes'])
    check_hashes(files)
    assert paired.workspace_snapshot() == snapshot
    prior.write_json(root/'sealed-before-scoring.json', seals)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--index', type=int)
    args = parser.parse_args()
    if args.index is None:
        run(args.output.resolve())
    else:
        worker(args.output.resolve(), args.index)
