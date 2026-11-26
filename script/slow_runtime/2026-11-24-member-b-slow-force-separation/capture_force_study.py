"""Generate matched bank-only and near-boundary load data with archived RLS settings."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import subprocess
import sys

HERE=Path(__file__).resolve().parent
PAIRED=HERE.parent/'2026-11-24-member-b-slow-paired-witness'
sys.path.insert(0,str(PAIRED))
from paired_witness import PARENT, context, prior, replay
from capture_transition_rls import capture_case, paired
from run_transition_rls import branch


def settings():
    old,(raw,_,_,_,_,_,config,variant)=context(PARENT)
    return old['witness'],raw['rules'],config,variant


def simulate(output,plan,case,bank_only):
    selected=plan|{'negative_bank_knots_s_deg':plan['bank_knots_s_deg']}
    capture_case(output,selected,case,bank_only)
    folder=output/case['name']
    flags,rules,config,variant=settings()
    with prior.estimation_guard():
        n,rows=replay.collect(folder,config)
        prepared=replay.windows(rows,n,rules,replay.tick(variant['window_s']),True)
        result=branch(folder/'restart',rows,n,variant,rules,prepared,config,'restart',flags)
    cap=folder/'capture-seal.json'
    record=dict(capture_sha256=prior.link.sha(cap),receipts=result['updates'],hashes=result['hashes'])
    prior.write_json(folder/'sealed.json',record)
    return record


def calibrate_placement(folder,spec,plan):
    cap=folder/'bank'/'restart'/'receipts.jsonl'
    with cap.open(encoding='utf-8') as f:
        issued=[r['issued_tick'] for r in map(json.loads,f)]
    bound=replay.tick(spec['anchor_min_s'])
    latest=replay.tick(plan['max_anchor_s'])
    anchor=next((tick for tick in issued if bound<=tick<=latest),None)
    if anchor is None:
        raise RuntimeError(f"No admissible control window for seed {spec['seed']}; all issue ticks: {issued}")
    event=anchor-spec['lead_ticks']
    return dict(seed=spec['seed'],bank_proposal_tick=anchor,load_event_tick=event,
                lead_ticks=spec['lead_ticks'],control_receipts_sha256=prior.link.sha(cap))


def capture_matched(output,plan,group,spec):
    folder=output/group/str(spec['seed'])
    case=dict(seed=spec['seed'],rho_after_m2=spec['rho_after_m2'],tilt='clean')
    neutral=plan|{'load_at_s':spec['anchor_min_s']}
    a=simulate(folder,neutral,case|{'name':'bank'},True)
    placement=calibrate_placement(folder,spec,plan)
    lock=folder/'placement.json'
    prior.write_json(lock,placement)
    b=simulate(folder,plan|{'load_at_s':placement['load_event_tick']*prior.PERIOD},case|{'name':'load'},False)
    prior.write_json(folder/'sealed.json',dict(bank=a,load=b,placement_sha256=prior.link.sha(lock)))
    print('Matched',group,spec['seed'],placement['bank_proposal_tick'],placement['load_event_tick'],
          a['receipts'],b['receipts'],flush=True)


def capture(root,plan,group):
    (root/group).mkdir(parents=True,exist_ok=False)
    snapshot=paired.workspace_snapshot()
    code={str(p):prior.link.sha(p) for p in (Path(__file__),HERE/'protocol.json')}
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                       '--root',str(root.parent),'--group',group,'--seed',str(spec['seed'])],check=True)
              for spec in plan['groups'][group]]
        for job in jobs:
            job.result()
    assert snapshot==paired.workspace_snapshot() and all(prior.link.sha(Path(p))==h for p,h in code.items())
    pairs={str(spec['seed']):prior.read_json(root/group/str(spec['seed'])/'sealed.json') for spec in plan['groups'][group]}
    prior.write_json(root/group/'sealed.json',dict(pairs=pairs,files=code))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--group',choices=('development','verification'),required=True)
    p.add_argument('--seed',type=int)
    a=p.parse_args()
    root=a.root.resolve()
    plan=prior.read_json(HERE/'protocol.json')
    if a.group=='verification':
        assert (root/'threshold-lock.json').is_file(), 'Development cutoff must be locked first'
    if a.seed is None:
        capture(root/'capture',plan,a.group)
    else:
        spec=next(c for c in plan['groups'][a.group] if c['seed']==a.seed)
        capture_matched(root/'capture',plan,a.group,spec)
