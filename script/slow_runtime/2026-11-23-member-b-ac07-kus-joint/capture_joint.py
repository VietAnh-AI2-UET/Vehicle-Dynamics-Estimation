"""Reuse the sealed M6 plant and B/M5 capture path with fresh M10 pairs."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

HERE = Path(__file__).resolve().parent
PREVIOUS = HERE.parent/'2026-11-23-member-b-ac07-profile-m6'
sys.path.insert(0,str(PREVIOUS))
import capture_m6 as previous

prior, paired = previous.prior, previous.paired


def plans():
    study = prior.read_json(HERE/'protocol.json')
    existing, base, thresholds = previous.plans()
    base.update(duration_s=study['duration_s'],cases=study['cases'],bank_knots_s_deg=study['bank_knots_s_deg'])
    base['tilt_sensor']['dropout_transition_s'] = study['dropout_s']
    development = (HERE/study['development']).resolve()
    assert prior.link.sha(development/'summary.json')==study['development_summary_sha256']
    assert prior.link.sha(development/'all-estimates-sealed.json')==study['development_seals_sha256']
    return study, existing, base, thresholds, development


def items(root, existing, experiment):
    return previous.work_items(root,existing,experiment)


def capture(root,index):
    _, baseline, experiment, _, development = plans()
    case, policy, folder = items(root,baseline,experiment)[index]
    if policy!='regression':
        previous.run_arm(root,case,experiment,policy)
        return
    old = development/'controls'/case
    seal = prior.read_json(old/'capture-seal.json')
    assert seal['exact_baseline_input']
    assert all(prior.link.sha(Path(p))==h for p,h in seal['files'].items())
    folder.mkdir(parents=True)
    prior.write_json(folder/'capture-seal.json',seal)
    prior.write_json(folder/'ax-output-guard.json',prior.read_json(old/'ax-output-guard.json'))


def main(root):
    root.mkdir(parents=True)
    study, existing, experiment, _, development = plans()
    before = paired.workspace_snapshot()
    old_frozen = prior.read_json(development/'capture-frozen.json')['files']
    assert all(prior.link.sha(Path(p))==h for p,h in old_frozen.items())
    paths = [Path(__file__),HERE/'protocol.json',development/'summary.json',development/'all-estimates-sealed.json']
    hashes = dict(old_frozen,**{str(p):prior.link.sha(p) for p in paths})
    prior.write_json(root/'capture-frozen.json',dict(protocol=study,experiment=experiment,files=hashes,workspace=before))
    jobs = items(root,existing,experiment)
    with ThreadPoolExecutor(max_workers=4) as pool:
        running = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--index',str(index)],check=True):folder
                for index,(_,_,folder) in enumerate(jobs)}
        for job in as_completed(running):
            job.result()
            print('Captured',running[job].relative_to(root),flush=True)
    assert before==paired.workspace_snapshot()
    assert all(prior.link.sha(Path(p))==h for p,h in hashes.items())


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--index',type=int)
    args = parser.parse_args()
    if args.index is None:
        main(args.output.resolve())
    else:
        capture(args.output.resolve(),args.index)
