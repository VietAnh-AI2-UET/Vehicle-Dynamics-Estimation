"""Capture an independent M10 pair with the existing source and observer."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
REFRESH = HERE.parent/'2026-11-24-member-b-slow-motion-refresh'
sys.path.insert(0,str(REFRESH))
from capture_refresh import configuration, make_case, paired, prior


def capture(root, plan, base):
    root.mkdir(parents=True,exist_ok=False)
    workspace = paired.workspace_snapshot()
    with ThreadPoolExecutor(max_workers=2) as executor:
        jobs = [executor.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                             '--output',str(root),'--case',case['name']],check=True) for case in plan['cases']]
        for job in jobs:
            job.result()
    assert workspace==paired.workspace_snapshot()
    prior.write_json(root/'capture-frozen.json',dict(workspace=workspace,protocol_sha256=prior.link.sha(HERE/'protocol.json'),
        cases={c['name']:prior.read_json(root/c['name']/'capture-seal.json') for c in plan['cases']}))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    root = args.output.resolve()
    plan = prior.read_json(HERE/'protocol.json')
    *_,base = configuration()
    if args.case is None:
        capture(root,plan,base)
    else:
        case = next(c for c in plan['cases'] if c['name']==args.case)
        experiment = dict(base[6],duration_s=plan['duration_s'],bank_knots_s_deg=plan['bank_knots_s_deg'])
        make_case(root,case,plan,experiment)
