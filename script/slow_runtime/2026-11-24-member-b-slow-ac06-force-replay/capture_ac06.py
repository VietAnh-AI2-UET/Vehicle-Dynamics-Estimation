"""Create six fresh 1650 kg M10 Cf-drop inputs before any scoring."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE=Path(__file__).resolve().parent
FORCE=HERE.parent/'2026-11-24-member-b-slow-force-separation'
sys.path.insert(0,str(FORCE))
from capture_force_study import PAIRED, PARENT, prior, paired, settings
from capture_transition_rls import capture_case
import capture_region


LOCK=FORCE/'run-verified-02'/'threshold-lock.json'
BASE=HERE.parent/'2026-11-23-member-b-slow-ac'/'protocol.json'


def configuration():
    plan=prior.read_json(HERE/'protocol.json')
    assert prior.link.sha(LOCK)==plan['threshold_anchor']
    lock=prior.read_json(LOCK)
    assert lock['qualified'] and lock['threshold_mps2']==plan['force_threshold_mps2']
    return plan


def short_case(root,spec):
    folder=root/spec['name']
    folder.mkdir(parents=True)
    sensor=folder/'road-tilt-observations.csv'
    _,_,options,_=settings()
    base=prior.read_json(BASE)
    config=prior.write_inputs(folder/'config',spec,base)
    previous=prior.m10.simulate

    def write(*args):
        states,conditions=previous(*args)
        capture_region.write_sensor(sensor,states,conditions,dict(spec,bank='flat'),options.experiment)
        return states,conditions

    with patch.object(prior.m10,'simulate',write):
        prior.m10.run(config,folder/'datasets')
    data=folder/'datasets'/spec['name']
    source=folder/'source'
    runtime=prior.capture(source,data,spec['name'],base['vehicle'],prior.link.IntegratedProfile(**base['sensor_profile']))
    files=(sensor,source/'runtime.json',source/'trace.csv',source/'packets.jsonl.gz')
    prior.write_json(folder/'capture-seal.json',dict(source=str(source),data=str(data),sensor=str(sensor),
        config=str(config),frames=runtime['counts']['frames'],files={str(path):prior.link.sha(path) for path in files}))


def long_case(root,spec,plan):
    inherited=capture_region.joint.generate

    def with_cf_drop(folder,case,protocol,maneuver,policy):
        moved=dict(case,event=spec['event'])
        return inherited(folder,moved,protocol,maneuver,policy)

    shape=dict(duration_s=spec['duration_s'],load_at_s=spec['event'][0],speed_kmh=54,
               bank_knots_s_deg=plan['bank_knots_s_deg'])
    case=dict(name=spec['name'],seed=spec['seed'],rho_after_m2=2800./1650.,tilt='clean')
    with patch.object(capture_region.joint,'generate',with_cf_drop):
        capture_case(root,shape,case,False)


def capture(output,plan):
    start=paired.workspace_snapshot()
    output.mkdir(parents=True,exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        tasks=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                       '--output',str(output),'--case',spec['name']],check=True) for spec in plan['fresh']]
        for job in tasks:
            job.result()
    assert start==paired.workspace_snapshot()
    files=(HERE/'protocol.json',Path(__file__),LOCK,BASE)
    prior.write_json(output/'sealed.json',dict(workspace=start,files={str(p):prior.link.sha(p) for p in files},
        cases={r['name']:prior.read_json(output/r['name']/'capture-seal.json') for r in plan['fresh']}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--case')
    a=p.parse_args()
    root=a.output.resolve()
    plan=configuration()
    if a.case:
        spec=next(r for r in plan['fresh'] if r['name']==a.case)
        if spec['family']=='short':
            short_case(root,spec)
        else:
            long_case(root,spec,plan)
        print('Captured',a.case,flush=True)
    else:
        capture(root,plan)
