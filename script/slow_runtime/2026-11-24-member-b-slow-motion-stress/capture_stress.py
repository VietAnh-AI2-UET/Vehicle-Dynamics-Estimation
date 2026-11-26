"""Generate off-grid inertia and independent tilt perturbations in M10."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from dataclasses import replace
from math import radians
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
MOTION = HERE.parent/'2026-11-24-member-b-slow-motion'
sys.path.insert(0,str(MOTION))
from replay_motion import previous_plans, paired, prior
import capture_region
import capture_m6


def plans():
    protocol = prior.read_json(HERE/'protocol.json')
    _,existing,experiment,baseline,source = previous_plans()
    motion = prior.read_json(MOTION/'protocol.json')
    experiment.update(duration_s=protocol['duration_s'],bank_knots_s_deg=protocol['bank_knots_s_deg'])
    return protocol,existing,experiment,baseline,motion,source


def effective(vehicle, added_mass, rho):
    return replace(vehicle,Iz=rho*(vehicle.m+added_mass)) if added_mass else vehicle


def mount_offset_deg(case,time):
    if case['tilt']!='bias':
        return 0.
    start,end = case['ramp_s']
    return case['offset_deg']*min(1.,max(0.,(time-start)/(end-start)))


def make_case(root,case,protocol,experiment):
    original = prior.m10.step
    sensor = capture_region.write_sensor

    def step(state,driver,active,vehicle,dt):
        return original(state,driver,active,effective(vehicle,active.m_add,case['rho_after_m2']),dt)

    def record(path,states,conditions,tag,plan):
        measured = conditions
        if case['tilt']=='bias':
            measured = [replace(c,bank=c.bank+radians(mount_offset_deg(case,s.t))) for s,c in zip(states,conditions,strict=True)]
        return sensor(path,states,measured,tag,plan)

    plant = dict(case,bank='transition',speed_kmh=protocol['speed_kmh'],load_at_s=protocol['load_at_s'])
    experiment['tilt_sensor']['dropout_transition_s'] = case.get('dropout_s',[1e6,1e6+1])
    with (patch.object(prior.m10,'step',step), patch.object(capture_region,'write_sensor',record),
          patch.object(capture_region,'arm_path',lambda output,seed,policy:output/case['name'])):
        capture_region.run_arm(root,plant,experiment,'fixed_iz')


def start(root):
    root.mkdir(parents=True)
    plan,_,_,_,_,old = plans()
    snapshot = paired.workspace_snapshot()
    inherited = prior.read_json(old/'capture-frozen.json')['files']
    assert all(prior.link.sha(Path(p))==h for p,h in inherited.items())
    files = dict(inherited,**{str(p):prior.link.sha(p) for p in
                 (Path(__file__),HERE/'protocol.json',MOTION/'protocol.json',Path(capture_m6.__file__))})
    prior.write_json(root/'capture-frozen.json',dict(protocol=plan,files=files,workspace=snapshot))
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
            '--output',str(root),'--case',c['name']],check=True):c['name'] for c in plan['cases']}
        for job in as_completed(jobs):
            job.result()
            print('Captured fresh M10',jobs[job],flush=True)
    assert snapshot==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p))==h for p,h in files.items())


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args=parser.parse_args()
    if args.case is None:
        start(args.output.resolve())
    else:
        p,_,x,_,_,_=plans()
        make_case(args.output.resolve(),next(c for c in p['cases'] if c['name']==args.case),p,x)
