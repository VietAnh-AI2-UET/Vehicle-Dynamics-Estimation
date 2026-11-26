"""Generate four fresh Cf drops independently of detector selection."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
AC06=HERE.parent/'2026-11-24-member-b-slow-ac06-force-replay'
sys.path.insert(0,str(AC06))
from capture_ac06 import configuration as ac06_plan, long_case, short_case, prior, paired


ARCHIVE=AC06/'run-verified'


def configuration():
    plan=prior.read_json(HERE/'protocol.json')
    assert prior.link.sha(ARCHIVE/'sealed-before-scoring.json')==plan['anchor']['sealed-before-scoring.json']
    return plan


def run(root,plan):
    root.mkdir(parents=True,exist_ok=False)
    snapshot=paired.workspace_snapshot()
    with ThreadPoolExecutor(max_workers=3) as workers:
        jobs=[workers.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
              '--output',str(root),'--case',record['name']],check=True) for record in plan['fresh']]
        for job in jobs:
            job.result()
    assert snapshot==paired.workspace_snapshot()
    sources={spec['name']:prior.link.sha(root/spec['name']/'capture-seal.json') for spec in plan['fresh']}
    prior.write_json(root/'sealed.json',dict(source_hashes=sources,workspace=snapshot,
                    protocol_sha256=prior.link.sha(HERE/'protocol.json'),script_sha256=prior.link.sha(Path(__file__))))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--case')
    a=p.parse_args()
    plan=configuration()
    if not a.case:
        run(a.output.resolve(),plan)
    else:
        spec=next(r for r in plan['fresh'] if r['name']==a.case)
        if spec['family']=='short':
            short_case(a.output.resolve(),spec)
        else:
            long_case(a.output.resolve(),spec,ac06_plan())
        print('Captured fresh marker case',a.case,flush=True)
