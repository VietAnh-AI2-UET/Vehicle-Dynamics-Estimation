"""Capture independent long AC-07 cases and their original M6 comparators."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
REGRESSION=HERE.parent/'2026-11-24-member-b-slow-motion-short-regression'
sys.path.insert(0,str(REGRESSION))
from setup_regression import configuration as original_config, confirmation_plans, paired, prior
from capture_stress import make_case
from run_stress import worker, verify_sizes_and_hashes


def configuration():
    plan=prior.read_json(HERE/'protocol.json')
    archive=(HERE/plan['prior_regression']).resolve()
    assert prior.link.sha(archive/'summary.json')==plan['prior_regression_summary_sha256']
    assert prior.link.sha(archive/'sealed-before-reference.json')==plan['prior_regression_seals_sha256']
    base=confirmation_plans()
    return plan,archive,original_config(),base


def run(root):
    plan,archive,_,_=configuration()
    root.mkdir(parents=True)
    state=paired.workspace_snapshot()
    inherited=prior.read_json(archive/'experiment-frozen.json')['files']
    files=dict(inherited,**{str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'protocol.json')})
    assert all(prior.link.sha(Path(p))==h for p,h in files.items())
    prior.write_json(root/'capture-frozen.json',dict(protocol=plan,files=files,workspace=state))
    with ThreadPoolExecutor(max_workers=2) as pool:
        jobs={pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--case',case['name']],check=True):case['name'] for case in plan['cases']}
        for job in as_completed(jobs):
            job.result()
            print('Sealed independent M10 and point fit',jobs[job],flush=True)
    names=[c['name'] for c in plan['cases']]
    assert state==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p))==h for p,h in files.items())
    prior.write_json(root/'source-seals.json',verify_sizes_and_hashes(root,names))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args=parser.parse_args()
    root=args.output.resolve()
    if args.case is None:
        run(root)
    else:
        plan,_,_,base=configuration()
        experiment=base[6]
        experiment.update(duration_s=plan['duration_s'],bank_knots_s_deg=plan['bank_knots_s_deg'])
        make_case(root,next(c for c in plan['cases'] if c['name']==args.case),plan,experiment)
        worker(root/args.case)
