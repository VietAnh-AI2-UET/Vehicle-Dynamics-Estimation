"""Frozen M3 force-balance development, held-out, regression and stresses."""
import argparse
import csv
import json
from pathlib import Path
import shutil

import numpy as np
import yaml

from .force_balance_study import OLD, ROOT, PREVIOUS, dump, run_case, sha

CASES={
    'ramp_straight':dict(duration=40.,ramp=True,bank=0.,cf=1.,event=22.),
    'ramp_bank_pos':dict(duration=40.,ramp=True,bank=3.,cf=1.,event=22.),
    'ramp_bank_neg':dict(duration=40.,ramp=True,bank=-3.,cf=1.,event=22.),
    'accelerated_turn':dict(duration=30.,ramp=False,bank=0.,cf=1.,event=18.,steer=8.),
    'flat_sine':dict(duration=30.,ramp=False,bank=0.,cf=1.,event=18.,steer=13.),
    'bank_sine_pos':dict(duration=30.,ramp=False,bank=3.,cf=1.,event=18.,steer=13.),
    'bank_sine_neg':dict(duration=30.,ramp=False,bank=-3.,cf=1.,event=18.,steer=13.),
    'cf_drop10':dict(duration=30.,ramp=False,bank=0.,cf=.9,event=18.,steer=13.),
    'cf_drop20':dict(duration=30.,ramp=False,bank=0.,cf=.8,event=18.,steer=13.),
    'bank_cf_drop':dict(duration=30.,ramp=False,bank=3.,cf=.9,event=18.,steer=13.)}


def latest_sim():
    import script
    script.__path__=[str(ROOT/'script')]
    from script.sim.run import run
    assert Path(__import__('script.sim.run',fromlist=['run']).__file__).resolve()==ROOT/'script/sim/run.py'
    return run


def generate_one(output,name,seed,spec):
    run=latest_sim();upstream=ROOT/'script/sim/configs'
    configs=output/'configs'/name;configs.mkdir(parents=True,exist_ok=False)
    shutil.copy2(upstream/'vehicle-true.csv',configs/'vehicle-true.csv')
    c=yaml.safe_load((upstream/('straight.yaml' if spec['ramp'] else 'sine_sweep.yaml')).read_text(encoding='utf-8'))
    c.update(seed=seed,duration_s=spec['duration'])
    c['scenario'].update(v_start_kmh=0. if spec['ramp'] else 54.,v_end_kmh=100. if spec['ramp'] else 54.,standstill_s=5.)
    if not spec['ramp']:c['scenario'].update(t_start=spec['steer'],ay_target=2.5,f_start_hz=.2,f_end_hz=.8)
    header=(upstream/'straight-disturbance.csv').read_text().splitlines()[0]
    rows=['0,0,0,0.3,0.02,0.05,1,1,0,0']
    bank,cf,event=spec['bank'],spec['cf'],spec['event']
    cr,mass=spec.get('cr',1.),spec.get('mass',0.)
    if bank or cf!=1. or cr!=1. or mass:
        rows.append(f'{event},{bank},0,0.3,0.02,0.05,{cf},{cr},{mass},0')
    (configs/(name+'-disturbance.csv')).write_text(header+'\n'+'\n'.join(rows)+'\n')
    if 'inertia_scale' in spec:
        vehicle=configs/'vehicle-true.csv'
        with vehicle.open(newline='',encoding='utf-8') as f:
            reader=csv.DictReader(f);fields=reader.fieldnames;values=list(reader)
        for r in values:
            if r['parameter']=='Iz':r['value']=str(float(r['value'])*spec['inertia_scale'])
        with vehicle.open('w',newline='',encoding='utf-8') as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(values)
    path=configs/(name+'.yaml');path.write_text(yaml.safe_dump(c,sort_keys=False),encoding='utf-8')
    paths=run(path,output/'datasets')
    return dict(seed=seed,spec=spec,config_sha256=sha(path),vehicle_source_sha256=sha(configs/'vehicle-true.csv'),
                files={p.name:sha(p) for p in paths},generator_source=str(ROOT/'script/sim/run.py'))


def colored_data(output):
    """Add AR noise to noise-free ego source, never read GT to make ego."""
    source=PREVIOUS/'negative-reviewed/clean-source/correlated'
    dest=output/'datasets/colored';shutil.copytree(source,dest)
    for file in dest.glob('correlated*'):file.rename(dest/file.name.replace('correlated','colored'))
    ego=dest/'colored-ego.csv'
    with ego.open(newline='',encoding='utf-8') as f:
        reader=csv.DictReader(f);fields=reader.fieldnames;rows=list(reader)
    rng=np.random.default_rng(4911);state=np.zeros(2);sd=np.array([.05,.05]);rho=.8
    for row in rows:
        state=rho*state+np.sqrt(1-rho*rho)*rng.normal(0.,sd)
        row['Yaw rate, raw']=str(float(row['Yaw rate, raw'])+state[0]) # degrees/s
        row['Lateral acceleration, raw']=str(float(row['Lateral acceleration, raw'])+state[1])
    with ego.open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows(rows)
    dump(output/'colored-generation.json',dict(seed=4911,temporal_rho=.8,
        source='noise-free raw ego only; no GT/reference read; filtered ECU columns unused',
        source_hashes={p.name:sha(p) for p in source.iterdir() if p.is_file()},
        files={p.name:sha(p) for p in dest.iterdir() if p.is_file()}))
    return dest


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--phase',choices=('development','validation','regression','negative'),required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    directory=Path(__file__).parents[1]
    dump(args.output/'source-freeze.json',{str(p.relative_to(directory)):sha(p) for p in
        [directory/'vde/force_balance_m3.py',directory/'benchmarks/force_balance_study.py',Path(__file__)]})
    results={}
    if args.phase in ('development','validation'):
        names=['ramp_straight','flat_sine','cf_drop10','bank_cf_drop'] if args.phase=='development' else list(CASES)
        seeds=[4701,4702] if args.phase=='development' else [4801,4802,4803]
        specs={}
        for seed in seeds:
            for scenario in names:
                name=f'{scenario}-s{seed}';specs[name]=dict(generate_one(args.output,name,seed,CASES[scenario]),scenario=scenario)
        dump(args.output/'datasets-manifest.json',specs)
        for name,spec in specs.items():
            start=spec['spec']['event']+2. if spec['spec']['cf']!=1. or spec['spec']['bank'] else 12.
            results[name]=run_case(args.output/'captures'/name,args.output/'datasets'/name,name,start=start)
            dump(args.output/'results.json',results)
    elif args.phase=='regression':
        # Existing native datasets; same data/current sources, all four ablations.
        for name in json.loads((OLD/'dataset-manifest.json').read_text())['specs']:
            results[name]=run_case(args.output/'captures'/name,OLD/'datasets'/name,name,
                                  start=20. if name.startswith('integration_') else 12.)
            dump(args.output/'results.json',results)
        # Frozen previous held-out inputs and original bank trace; don't re-run
        # a baseline already captured byte-for-byte on the exact same data.
        previous=json.loads((PREVIOUS/'validation/datasets-manifest.json').read_text())
        for name,spec in previous.items():
            for file,h in spec['files'].items():assert sha(PREVIOUS/'validation/datasets'/name/file)==h
            results[name]=run_case(args.output/'captures'/name,PREVIOUS/'validation/datasets'/name,name,
                profiles=('force_balance',),start=20. if spec['bank_deg'] or spec['cf_scale']!=1. else 12.,
                cached=PREVIOUS/'validation/captures'/name)
            dump(args.output/'results.json',results)
    else:
        faults=('missing_level','missing_noise','missing_projection','missing_rear_model','wrong_rear_clock',
            'wrong_rear_nominal','unapproved_rear','rear_expire','cal_expire','revoke','missing_ay',
            'hold_ay50','hold_imu50','colored_unknown','hidden_bias','hidden_roll','gyro_spike','m3_reset')
        for fault in faults:
            results[fault]=run_case(args.output/'captures'/fault,OLD/'datasets/integration_flat','integration_flat',
                profiles=('old_bank','force_balance'),fault=fault,start=18.)
            dump(args.output/'results.json',results)
        base=CASES['flat_sine']
        stress=dict(rear_drop20=dict(base,cr=.8),rear_drop40=dict(base,cr=.6),
                    inertia_wrong20=dict(base,inertia_scale=1.2),load_mismatch=dict(base,mass=300.))
        specs={}
        for name,spec in stress.items():
            specs[name]=generate_one(args.output,name,4901,spec)
            results[name]=run_case(args.output/'captures'/name,args.output/'datasets'/name,name,
                profiles=('old_bank','force_balance'),start=20.)
            dump(args.output/'results.json',results)
        dump(args.output/'stress-manifest.json',specs)
        correlated=PREVIOUS/'negative-reviewed/datasets/correlated'
        results['correlated_imu']=run_case(args.output/'captures/correlated_imu',correlated,'correlated',
            profiles=('old_bank','force_balance'),noise=dict(yaw_rate_degs=.05,ay=.05,speed_kmh=.1,gyro_ay_rho=.6),start=20.)
        colored=colored_data(args.output)
        for fault in ('colored_unknown','hidden_colored_white_claim'):
            results[fault+'_actual']=run_case(args.output/'captures'/(fault+'_actual'),colored,'colored',
                profiles=('old_bank','force_balance'),fault='colored_unknown' if fault=='colored_unknown' else None,start=20.)
        dump(args.output/'results.json',results)
    print('Phase complete',args.phase,args.output,flush=True)


if __name__=='__main__':main()
