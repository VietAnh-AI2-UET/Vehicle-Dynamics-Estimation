"""Create sealed motion predictions, then score them in a separate stage."""

import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import subprocess
import sys

from replay_motion import HERE, PREVIOUS, causal, configuration, paired, previous_plans, prior, replay
import tilt_source


def verify_hashes(files):
    assert all(prior.link.sha(Path(p))==h for p,h in files.items())


def run(root):
    plan,original = configuration()
    root.mkdir(parents=True)
    before = paired.workspace_snapshot()
    scripts = (Path(__file__),HERE/'replay_motion.py',HERE/'motion.py',HERE/'protocol.json',
               Path(tilt_source.__file__),Path(causal.lateral.__file__),
               PREVIOUS/'protocol.json',Path(previous_plans.__code__.co_filename))
    hashes = {str(p):prior.link.sha(p) for p in scripts}
    prior.write_json(root/'frozen.json',dict(protocol=plan,files=hashes,workspace=before))
    with ThreadPoolExecutor(max_workers=4) as pool:
        work = {pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                '--output',str(root),'--case',case],check=True):case for case in plan['cases']}
        for job in as_completed(work):
            job.result()
            print('Sealed motion trace',work[job],flush=True)
    archives = {case:prior.read_json(root/case/'sealed.json') for case in plan['cases']}
    assert all(prior.link.sha(root/c/'trace.csv.gz')==v['sha256'] for c,v in archives.items())
    verify_hashes(hashes)
    assert before==paired.workspace_snapshot()
    prior.write_json(root/'all-traces-sealed.json',archives)


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case')
    args = parser.parse_args()
    output = args.output.resolve()
    if args.case is None:
        run(output)
    else:
        plan,original = configuration()
        _,_,experiment,_,_ = previous_plans()
        assert args.case in plan['cases']
        replay(args.case,original,output/args.case,plan,experiment['tilt_sensor'])
