"""Learn only the negative-evidence threshold, then run and seal each replay."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys
from unittest.mock import patch

from capture_regime import HERE, REGRESSION, configuration, paired, prior, verify_sizes_and_hashes
import confirm
from reconstruct import reconstruct
from regime import ChangeConfirmation, train
from run_m6 import calibration_data
from short_window import ShortConfirmation
from validation import load


def items(root,plan,original):
    original_plan,m6,_,_=original
    return [(root/'archived'/c,m6/c,False) for c in original_plan['cases']]+[
            (root/'fresh'/c['name'],root/c['name'],True) for c in plan['cases']]


def worker(root,index):
    plan,_,original,base=configuration()
    old_plan,m6,_,calibration_path=original
    short,_,_,previous,stress,profile,experiment,motion=base
    output,source,new=items(root,plan,original)[index]
    if not new:
        stored=prior.read_json(m6/'all-estimates-sealed.json')[str(source)]['point']
        assert stored==prior.read_json(source/'m6-isolated'/'sealed.json')
    conf=previous['validation']
    cutoff=prior.read_json(calibration_path)['short']['limits']
    change=prior.read_json(root/'change-calibration.json')['cutoff']
    duration=short['short_validation_s']
    assert duration==old_plan['confirm_s']
    with prior.estimation_guard():
        n,frames=load(source,experiment,conf)
        models=[('veto',lambda s,l:ChangeConfirmation(s,l,duration,change))]
        if new:
            models.append(('control',lambda s,l:ShortConfirmation(s,l,duration)))
        for tag,make in models:
            dest=output/tag
            with patch.object(confirm,'Confirmation',make):
                confirm.replay(dest,frames,n,experiment,conf,stress['guard'],calibration_data(profile),
                               cutoff,motion['warmup_s'])
            sealed=reconstruct(dest,source,n)
            prior.write_json(dest/'parameters-sealed.json',sealed)


def main(root):
    p,archive,original,base=configuration()
    _,old,older,previous,stress,prior_profile,experiment,_=base
    snapshot=paired.workspace_snapshot()
    capture=prior.read_json(root/'capture-frozen.json')
    assert snapshot==capture['workspace'] and capture['protocol']==p
    paths=(Path(__file__),HERE/'regime.py')
    files=dict(capture['files'],**{str(k):prior.link.sha(k) for k in paths})
    assert all(prior.link.sha(Path(f))==h for f,h in files.items())
    names=[c['name'] for c in p['cases']]
    assert verify_sizes_and_hashes(root,names)==prior.read_json(root/'source-seals.json')
    assert verify_sizes_and_hashes(old,['fresh-clean'])['fresh-clean']==prior.read_json(
        old/'comparators-sealed.json')['fresh-clean']
    assert verify_sizes_and_hashes(older,['interior-clean'])['interior-clean']==prior.read_json(
        older/'all-estimates-sealed.json')['interior-clean']
    prior.write_json(root/'experiment-frozen.json',dict(workspace=snapshot,files=files,protocol=p))
    samples=[]
    for name,source,event in [('earlier-clean',older/'interior-clean',stress['load_at_s']),
                              ('previous-clean',old/'fresh-clean',previous['load_at_s'])]:
        n,frames=load(source,experiment,previous['validation'])
        samples.append((name,n,frames,round(event/prior.PERIOD)))
    calibration=train(samples,p['change'],previous['validation'],stress['guard'],
        calibration_data(prior_profile),experiment,original[0]['confirm_s'])
    rule=root/'change-calibration.json'
    prior.write_json(rule,calibration)
    digest=prior.link.sha(rule)
    print('Frozen model-change gain',calibration['cutoff'],flush=True)
    work=items(root,p,original)
    with ThreadPoolExecutor(max_workers=4) as pool:
        jobs={pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--index',str(i)],check=True):target for i,(target,_,_) in enumerate(work)}
        for job in as_completed(jobs):
            job.result()
            print('Sealed',jobs[job].relative_to(root),flush=True)
    seals={}
    for out,_,new in work:
        for variation in ('veto','control') if new else ('veto',):
            target=out/variation
            seals[str(target)]=prior.read_json(target/'parameters-sealed.json')
    assert all(prior.link.sha(Path(f))==h for s in seals.values() for f,h in s['hashes'].items())
    assert all(prior.link.sha(Path(p))==h for p,h in files.items())
    assert prior.link.sha(rule)==digest and snapshot==paired.workspace_snapshot()
    prior.write_json(root/'all-predictions-sealed.json',seals)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--index',type=int)
    args=parser.parse_args()
    root=args.output.resolve()
    if args.index is None:
        main(root)
    else:
        worker(root,args.index)
