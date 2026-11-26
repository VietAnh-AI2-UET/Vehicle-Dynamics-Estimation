"""Capture new M10 stress cases and prepare their shared frozen comparators."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
OLD=HERE.parent/'2026-11-24-member-b-slow-motion-confirm'
sys.path.insert(0,str(OLD))
from capture_confirm import configuration as earlier, capture_stress, paired, prior
from run_stress import verify_sizes_and_hashes, worker


def configuration():
    plan=prior.read_json(HERE/'protocol.json')
    archive=(HERE/plan['archive']).resolve()
    anchors={'summary.json':'archive_score_sha256','confirmation-calibration.json':'archive_calibration_sha256',
             'comparators-sealed.json':'archive_comparators_sha256'}
    assert all(prior.link.sha(archive/name)==plan[key] for name,key in anchors.items())
    previous,older,stress,control,experiment,_,motion=earlier()
    experiment.update(duration_s=plan['duration_s'],bank_knots_s_deg=plan['bank_knots_s_deg'])
    return plan,archive,older,previous,stress,control,experiment,motion


def run(root):
    plan,archive,*_=configuration()
    root.mkdir(parents=True)
    state=paired.workspace_snapshot()
    files=prior.read_json(archive/'experiment-frozen.json')
    files.update({str(f):prior.link.sha(f) for f in (Path(__file__),HERE/'protocol.json')})
    assert all(prior.link.sha(Path(f))==h for f,h in files.items())
    prior.write_json(root/'capture-frozen.json',dict(protocol=plan,files=files,workspace=state))
    names=[c['name'] for c in plan['cases']]
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs={pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--case',name],check=True):name for name in names}
        for job in as_completed(jobs):
            job.result()
            print('Sealed fresh capture and comparator',jobs[job],flush=True)
    assert state==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(f))==h for f,h in files.items())
    prior.write_json(root/'comparators-sealed.json',verify_sizes_and_hashes(root,names))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args=parser.parse_args()
    root=args.output.resolve()
    if args.case is None:
        run(root)
    else:
        plan,_,_,_,_,_,experiment,_=configuration()
        case=next(c for c in plan['cases'] if c['name']==args.case)
        capture_stress.make_case(root,case,plan,experiment)
        worker(root/args.case)
