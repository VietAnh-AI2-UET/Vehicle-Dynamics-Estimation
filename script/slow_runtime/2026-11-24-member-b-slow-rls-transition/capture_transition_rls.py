"""Use M10 to produce independent load and bank-only transition controls."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent/'2026-11-24-member-b-slow-raw-rls'
sys.path.insert(0,str(PREVIOUS))
from capture_raw_rls import configuration, make_case, paired, prior
import capture_region


def capture_case(output, plan, case, bank_only):
    *_,base = configuration()
    knots = plan['negative_bank_knots_s_deg'] if bank_only else plan['bank_knots_s_deg']
    experiment = dict(base[6],duration_s=plan['duration_s'],bank_knots_s_deg=knots)
    generate = capture_region.joint.generate

    def without_load(folder, plant, protocol, maneuver, policy):
        neutral = dict(plant,event=[plant['event'][0],1.,1.,0.])
        return generate(folder,neutral,protocol,maneuver,policy)

    if bank_only:
        with patch.object(capture_region.joint,'generate',without_load):
            make_case(output,case,plan,experiment)
    else:
        make_case(output,case,plan,experiment)


def capture(output, plan):
    output.mkdir(parents=True,exist_ok=False)
    start = paired.workspace_snapshot()
    cases = plan['cases']+plan['negative_controls']
    with ThreadPoolExecutor(max_workers=3) as executor:
        jobs = [executor.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                         '--output',str(output),'--case',case['name']],check=True) for case in cases]
        for job in jobs:
            job.result()
    assert start==paired.workspace_snapshot()
    prior.write_json(output/'weather-sealed.json',dict(workspace=start,protocol_sha256=prior.link.sha(HERE/'protocol.json'),
        captures={c['name']:prior.read_json(output/c['name']/'capture-seal.json') for c in cases}))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--case')
    a=p.parse_args()
    plan=prior.read_json(HERE/'protocol.json')
    if a.case:
        negative=next((c for c in plan['negative_controls'] if c['name']==a.case),None)
        case=negative or next(c for c in plan['cases'] if c['name']==a.case)
        capture_case(a.output.resolve(),plan,case,negative is not None)
    else:
        capture(a.output.resolve(),plan)
