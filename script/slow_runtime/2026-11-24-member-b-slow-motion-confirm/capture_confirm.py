"""Capture independent stress seeds using the existing M10 capture implementation."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
STRESS = HERE.parent/'2026-11-24-member-b-slow-motion-stress'
sys.path.insert(0,str(STRESS))
import capture_stress

prior, paired = capture_stress.prior, capture_stress.paired


def configuration():
    p = prior.read_json(HERE/'protocol.json')
    archived = (HERE/p['archive']).resolve()
    assert prior.link.sha(archived/'summary.json')==p['archive_summary_sha256']
    assert prior.link.sha(archived/'all-estimates-sealed.json')==p['archive_seals_sha256']
    stress,previous,experiment,baseline,motion,_ = capture_stress.plans()
    experiment.update(duration_s=p['duration_s'],bank_knots_s_deg=p['bank_knots_s_deg'])
    return p,archived,stress,previous,experiment,baseline,motion


def run(root):
    p,archive,*_ = configuration()
    root.mkdir(parents=True)
    before = paired.workspace_snapshot()
    digests = prior.read_json(archive/'replay-frozen.json')
    digests.update({str(f):prior.link.sha(f) for f in (Path(__file__),HERE/'protocol.json')})
    assert all(prior.link.sha(Path(f))==h for f,h in digests.items())
    prior.write_json(root/'capture-frozen.json',dict(workspace=before,files=digests,protocol=p))
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs={pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
            '--output',str(root),'--case',c['name']],check=True):c['name'] for c in p['cases']}
        for job in as_completed(jobs):
            job.result()
            print('Captured new seed',jobs[job],flush=True)
    assert before==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(f))==h for f,h in digests.items())


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args=parser.parse_args()
    root=args.output.resolve()
    if args.case is None:
        run(root)
    else:
        p,_,_,_,exp,_,_=configuration()
        capture_stress.make_case(root,next(c for c in p['cases'] if c['name']==args.case),p,exp)
