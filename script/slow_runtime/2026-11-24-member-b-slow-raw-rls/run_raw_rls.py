"""Run the frozen development grid or the selected policy on independent inputs."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from itertools import product
from pathlib import Path
import subprocess
import sys

from capture_raw_rls import HERE, REFRESH, configuration, prior
from replay_raw_rls import check_hashes, collect, replay, tick, windows
from run_hold import settings
from run_refresh import tasks
import raw_model
import replay_raw_rls


def options(root):
    plan = prior.read_json(HERE/'protocol.json')
    archive = REFRESH/'run-verified'
    assert prior.link.sha(archive/'sealed-before-scoring.json')==plan['archive_seal_sha256']
    refresh,between,seq,hold,edge,early,original,base = configuration()
    sources = {f'{group}/{name}':source for group,name,source,_ in
               tasks(archive,refresh,between,seq,hold,edge,original[1])}
    for case in plan['cases']:
        sources[case['name']] = root/'capture'/case['name']
    return plan,archive,refresh,sources,original,base,settings(early,original,base)


def variants(plan):
    grid = plan['grid']
    names = ('window_s','forgetting','inertia')
    return [dict(zip(names,p,strict=True)) for p in product(*(grid[n] for n in names))]


def variant_name(value):
    return f"{value['inertia']}-w{round(100*value['window_s'])}-f{round(100*value['forgetting'])}"


def implementation():
    return {str(p):prior.link.sha(p) for p in
            (Path(__file__),HERE/'protocol.json',Path(raw_model.__file__),Path(replay_raw_rls.__file__))}


def sealed_winner(root, plan):
    selected = prior.read_json(root/'selected.json')
    assert selected['development_seal_sha256']==prior.link.sha(root/'development-seal.json')
    frozen = prior.read_json(root/'development-seal.json')
    assert selected['variant'] in variants(plan) and frozen['implementation']==implementation()
    return selected['variant']


def worker(root, group, case):
    plan,_,_,sources,_,_,s = options(root)
    selected = variants(plan) if group=='development' else [sealed_winner(root,plan)]
    source = sources[case]
    rules = plan['rules']
    with prior.estimation_guard():
        n,rows = collect(source,s)
        computed = {}
        results = {}
        for value in selected:
            width,joint = tick(value['window_s']),value['inertia']=='joint'
            if (width,joint) not in computed:
                computed[width,joint] = windows(rows,n,rules,width,joint)
            name = variant_name(value)
            target = root/group/case/name
            results[name] = replay(target,rows,n,value,rules,computed[width,joint],s.warm)
            print('Sealed',group,case,name,results[name]['updates'],flush=True)
    prior.write_json(root/group/case/'case-seal.json',
                     dict(source=str(source),source_seal=prior.link.sha(source/'capture-seal.json'),variants=results))


def run(root, group):
    plan,_,_,sources,_,_,_ = options(root)
    frozen = implementation()
    if group=='development':
        cases = plan['development_cases']
    else:
        sealed_winner(root,plan)
        names = [r['name'] for r in plan['cases']]
        cases = names+plan['controls']+plan['regressions']
        cap = prior.read_json(root/'capture'/'capture-frozen.json')
        assert cap['protocol_sha256']==prior.link.sha(HERE/'protocol.json')
        for case in names:
            assert cap['cases'][case]==prior.read_json(sources[case]/'capture-seal.json')
            check_hashes(cap['cases'][case]['files'])
    (root/group).mkdir(parents=True,exist_ok=False)
    with ThreadPoolExecutor(max_workers=2) as executor:
        jobs = [executor.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                    '--root',str(root),'--group',group,'--case',case],check=True) for case in cases]
        for job in jobs:
            job.result()
    assert frozen==implementation()
    prior.write_json(root/(group+'-seal.json'),dict(implementation=frozen,
        cases={case:prior.read_json(root/group/case/'case-seal.json') for case in cases},
        winner_sha256=prior.link.sha(root/'selected.json') if group=='verification' else None))


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--group',choices=('development','verification'),required=True)
    p.add_argument('--case')
    a = p.parse_args()
    root = a.root.resolve()
    if a.case is None:
        run(root,a.group)
    else:
        worker(root,a.group,a.case)
