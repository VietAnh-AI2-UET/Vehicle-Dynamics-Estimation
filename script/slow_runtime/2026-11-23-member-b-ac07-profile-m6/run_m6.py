"""Build all isolated M6 traces before opening any simulation reference."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

from capture_m6 import CAUSAL, HERE, PROFILE, paired, plans, prior, work_items
from run_profile import audit_pairs, causal
from score_trajectory import score_arm
from track import replay


def calibration_data(definition):
    path = (HERE/definition['calibration']).resolve()
    assert prior.link.sha(path)==definition['calibration_sha256']
    return prior.read_json(path)


def main(root):
    definition, experiment, baseline = plans()
    workspace = paired.workspace_snapshot()
    captured = prior.read_json(root/'capture-frozen.json')
    assert captured['definition']==definition and captured['experiment']==experiment
    assert captured['workspace']==workspace
    assert all(prior.link.sha(Path(p))==h for p,h in captured['files'].items())
    calibration_data(definition)
    tilt = CAUSAL.parent/'2026-11-23-member-b-ac07-independent-tilt'
    files = [Path(__file__), HERE/'track.py', HERE/'score_trajectory.py', CAUSAL/'fit_region.py', CAUSAL/'study.py',
             PROFILE/'profile_region.py', PROFILE/'run_profile.py', tilt/'tilt_source.py', Path(causal.lateral.__file__)]
    digests = {str(p):prior.link.sha(p) for p in files}
    prior.write_json(root/'replay-frozen.json',dict(files=digests,
        frozen_calibration_sha256=definition['calibration_sha256']))

    work = work_items(root,definition,experiment)
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--folder',str(folder)],check=True):folder for _,_,folder in work}
        for job in as_completed(jobs):
            job.result()
            print('Sealed isolated M6', jobs[job].relative_to(root), flush=True)

    archives = {str(f):prior.read_json(f/'m6-isolated'/'sealed.json') for _,_,f in work}
    for folder, seal in archives.items():
        assert all(prior.link.sha(Path(p))==h for p,h in seal['hashes'].items())
        assert prior.link.sha(Path(folder)/'blind-fits.jsonl.gz')==seal['blind_fit_sha256']
    prior.write_json(root/'all-estimates-sealed.json',archives)
    scored, pairs = [], []
    for case,policy,folder in work:
        report, event = score_arm(folder,case,policy,baseline)
        report['runtime'] = archives[str(folder)]
        report['longitudinal_export_guard_count'] = len(prior.read_json(folder/'ax-output-guard.json'))
        if policy!='regression':
            pairs.append(((case,policy,folder),event))
        scored.append(report)

    # The candidate appends only profile columns. Pair parity is defined on the incoming B/M5 baseline.
    originals = [((c,p,f),(None,None,{'event':event},prior.table(f/'source'/'trace.csv')[:causal.tick(event['t'])]))
                 for (c,p,f),event in pairs]
    checks = audit_pairs(originals)
    for folder, seal in archives.items():
        assert all(prior.link.sha(Path(p))==h for p,h in seal['hashes'].items())
    assert all(prior.link.sha(Path(p))==h for p,h in digests.items())
    assert all(prior.link.sha(Path(p))==h for p,h in captured['files'].items())
    assert workspace==paired.workspace_snapshot()

    long_cases = [a for a in scored if a['policy']!='regression']
    straight = [a for a in scored if a['policy']=='regression' and a['case'].startswith('ac05')]
    cf = next(a for a in scored if a['case']=='ac06_cf10')
    result = dict(cases=scored, paired_input_checks=checks, UI_M6_locked=True,
        updated_upstream=0, total_frames=sum(a['runtime']['frame_count'] for a in scored),
        isolated_updates=sum(a['runtime']['updates'] for a in scored),
        ac05_pass=all(a['profile']['passes']['profile'] for a in straight), ac06_pass=cf['profile']['pass_ratio_event'],
        ac07_10s_exposure_count=sum(a['exposure']['exposure_met'] for a in long_cases),
        ac07_point_pass_count=sum(a['exposure']['exposure_met'] and a['profile']['pass_ratio_event'] for a in long_cases),
        ac07_heldout_case_count=len(long_cases), all_traces_sealed_before_scoring=True)
    prior.write_json(root/'summary.json',result)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--folder',type=Path)
    args = parser.parse_args()
    if args.folder is None:
        main(args.output.resolve())
    else:
        definition,experiment,_ = plans()
        allowed = {k:experiment[k] for k in ('fit','tilt_sensor','static_bias','profile','score')}
        replay(args.folder.resolve(),calibration_data(definition),allowed)
