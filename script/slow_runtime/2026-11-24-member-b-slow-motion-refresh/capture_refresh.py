"""Capture a paired independent M10 test for confirmation renewal."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
BETWEEN = HERE.parent/'2026-11-24-member-b-slow-motion-between-fits'
ANCHOR = BETWEEN/'run-verified'
sys.path.insert(0,str(BETWEEN))
from capture_between import (ARCHIVE as SEQUENTIAL_RUN, TRANSITION, configuration as between_configuration,
                             make_case, paired, prior, verify_sizes_and_hashes, worker)


def configuration():
    plan = prior.read_json(HERE/'protocol.json')
    assert all(prior.link.sha(ANCHOR/p)==h for p,h in plan['anchors'].items())
    between,(seq,(hold,edge,_,(early,original,base))) = between_configuration()
    return plan,between,seq,hold,edge,early,original,base


def capture(root,plan):
    root.mkdir(parents=True)
    snapshot = paired.workspace_snapshot()
    files = prior.read_json(ANCHOR/'replay-frozen.json')['files']
    files.update({str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'protocol.json')})
    assert all(prior.link.sha(Path(f))==h for f,h in files.items())
    names = [r['name'] for r in plan['cases']]
    with ThreadPoolExecutor(max_workers=2) as pool:
        tasks = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                    '--output',str(root),'--case',name],check=True):name for name in names}
        for task in as_completed(tasks):
            task.result()
            print('Sealed independent M10',tasks[task],flush=True)
    assert snapshot==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(f))==h for f,h in files.items())
    prior.write_json(root/'capture-frozen.json',dict(workspace=snapshot,protocol=plan,files=files,
                    source_seals=verify_sizes_and_hashes(root,names)))


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args=parser.parse_args()
    plan,*_,base=configuration()
    root=args.output.resolve()
    if args.case is None:
        capture(root,plan)
    else:
        experiment=dict(base[6],duration_s=plan['duration_s'],bank_knots_s_deg=plan['bank_knots_s_deg'])
        case=next(r for r in plan['cases'] if r['name']==args.case)
        make_case(root,case,plan,experiment)
        worker(root/case['name'])
