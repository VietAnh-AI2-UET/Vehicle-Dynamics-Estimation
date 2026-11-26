"""Generate two development-only Cf drops, leaving archived controls sealed."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
TRANSITION=HERE.parent/'2026-11-24-member-b-slow-rls-transition'
sys.path.insert(0,str(TRANSITION))
from run_transition_rls import context, prior, replay, branch
from capture_region import write_sensor

PARENT=TRANSITION/'run-verified'


def capture(root,case):
    parent,(old,_,_,_,_,_,settings,variant)=context(PARENT)
    target=root/case['name']
    target.mkdir(parents=True)
    sensor=target/'road-tilt-observations.csv'
    base=prior.read_json(HERE.parent/'2026-11-23-member-b-slow-ac/protocol.json')
    config=prior.write_inputs(target/'config',case,base)
    simulate=prior.m10.simulate

    def acquire(*args):
        states,conditions=simulate(*args)
        write_sensor(sensor,states,conditions,dict(case,bank='flat'),settings.experiment)
        return states,conditions

    with patch.object(prior.m10,'simulate',acquire):
        prior.m10.run(config,target/'datasets')
    data=target/'datasets'/case['name']
    source=target/'source'
    runtime=prior.capture(source,data,case['name'],base['vehicle'],
                          prior.link.IntegratedProfile(**base['sensor_profile']))
    relevant=(sensor,source/'trace.csv',source/'packets.jsonl.gz',source/'runtime.json')
    prior.write_json(target/'capture-seal.json',dict(source=str(source),data=str(data),sensor=str(sensor),
        config=str(config),frames=runtime['counts']['frames'],files={str(p):prior.link.sha(p) for p in relevant}))
    rules=old['rules']
    with prior.estimation_guard():
        n,rows=replay.collect(target,settings)
        windows=replay.windows(rows,n,rules,replay.tick(variant['window_s']),True)
        result=branch(target/'both',rows,n,variant,rules,windows,settings,'both',parent['witness'])
    prior.write_json(target/'seal.json',dict(capture_sha=prior.link.sha(target/'capture-seal.json'),files=result['hashes']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--case')
    args=p.parse_args()
    plan=prior.read_json(HERE/'protocol.json')
    root=args.output.resolve()
    if args.case:
        capture(root,next(c for c in plan['development_cf'] if c['name']==args.case))
    else:
        root.mkdir(parents=True,exist_ok=False)
        with ThreadPoolExecutor(max_workers=2) as pool:
            jobs=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                          '--output',str(root),'--case',c['name']],check=True) for c in plan['development_cf']]
            for job in jobs:
                job.result()
