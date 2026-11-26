"""Score frozen proposals and their held model using identical later sensor samples."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from types import SimpleNamespace

from capture_development_cf import HERE, PARENT, context, prior, replay
from run_transition_rls import CALIBRATION, OLD, make_witness
from run_confirm import read_csv

import numpy as np


def study_context(root,group):
    study=prior.read_json(HERE/'protocol.json')
    names=('development-seal.json','verification-seal.json')
    assert all(prior.link.sha(PARENT/name)==study['parent_anchor'][name] for name in names)
    previous,(_,_,_,sources,_,_,settings,variant)=context(PARENT)
    manifest=prior.read_json(PARENT/(group+'-seal.json'))
    subjects={}
    for case,item in manifest['cases'].items():
        source=sources[case]
        assert Path(item['source'])==source and item['source_sha256']==prior.link.sha(source/'capture-seal.json')
        subjects[case]=(source,PARENT/group/case/study['branch'],item['variants'][study['branch']]['hashes'])
    if group=='development':
        for definition in study['development_cf']:
            case=definition['name']
            source=root/'capture'/case
            seal=prior.read_json(source/'seal.json')
            assert prior.link.sha(source/'capture-seal.json')==seal['capture_sha']
            subjects[case]=(source,source/'both',seal['files'])
    return study,previous,settings,variant,subjects


def fingerprints():
    return {str(p):prior.link.sha(p) for p in
            (Path(__file__),HERE/'protocol.json',HERE/'score_paired_witness.py',HERE/'capture_development_cf.py',CALIBRATION)}


def indexed_events(log):
    stages,results={},{}
    terminal={'published','transition_veto','pending_expired','source_break'}
    for record in log:
        if record['reason']=='staged':
            tick=record['tick']
            assert tick not in stages
            stages[tick]=record
        elif record['reason'] in terminal:
            stage=record['stage_tick']
            assert stage in stages and stage not in results and stage<record['tick']
            results[stage]=record
    return stages,results


def gain(candidate,held,scale):
    def normalized(metrics,keys):
        return float(np.sqrt(np.mean([(metrics[key]/scale[key])**2 for key in keys])))
    yaw=(held['yaw_rmse']-candidate['yaw_rmse'])/scale['yaw_rmse']
    force=(held['force_rmse']-candidate['force_rmse'])/scale['force_rmse']
    rms=('yaw_rmse','force_rmse')
    return dict(yaw=yaw,force=force,both_channels=min(yaw,force),
                joint=normalized(held,rms)-normalized(candidate,rms),
                joint_with_drift=normalized(held,tuple(scale))-normalized(candidate,tuple(scale)))


def compare_at(score, provisional, held, rows, end, scale):
    identity=rows[provisional.stamp]['identity']
    assert identity==rows[end]['identity']
    a=score(provisional,end,identity)
    b=score(held,end,identity)
    anchor=('start_tick','oldest_tick','stop_tick','frames','reference_start_tick')
    assert (a is None)==(b is None)
    if a is None:
        return None
    assert all(a[key]==b[key] for key in anchor)
    assert provisional.stamp<a['oldest_tick']<=a['start_tick']<=a['stop_tick']==end
    digest=hashlib.sha256(''.join(rows[i]['sha'] for i in range(a['start_tick'],end+1)).encode()).hexdigest()
    return dict(**{key:a[key] for key in anchor},gate=rows[end]['gate'],source_sequence_sha256=digest,
                candidate=a['metrics'],held=b['metrics'],gain=gain(a['metrics'],b['metrics'],scale),
                absolute_pass=not a['failed_metrics'],absolute_failed=a['failed_metrics'])


def paired_first(score,provisional,held,rows,terminal,flags,limits):
    t=provisional.stamp
    duration=replay.tick(flags['duration_s'])
    spacing=replay.tick(flags['check_every_s'])
    last_probe=None
    for end in range(t+duration,min(len(rows),terminal+1,t+replay.tick(flags['max_wall_s'])+1)):
        if not rows[end]['gate'] and last_probe is not None and end-last_probe<spacing:
            continue
        last_probe=end
        probe=compare_at(score,provisional,held,rows,end,limits)
        if probe is not None:
            return probe
    return None


def extract(root,group,case):
    _,parent,settings,variant,subjects=study_context(root,group)
    source,branch,hashes=subjects[case]
    replay.check_hashes(hashes)
    out=root/group/case
    out.mkdir(parents=True,exist_ok=False)
    with prior.estimation_guard():
        nominal,rows=replay.collect(source,settings)
        params=read_csv(branch/'parameters.csv.gz')
        assert len(params)==len(rows)
        stages,terminal=indexed_events(prior.read_json(branch/'decision-events.json'))
        with (branch/'receipts.jsonl').open(encoding='utf-8') as f:
            receipts={r['version']:r for r in map(json.loads,f)}
        flags=parent['witness']
        limits=prior.read_json(CALIBRATION)['selected']['limits']
        rules=prior.read_json(OLD.parent/'protocol.json')['rules']
        score=make_witness(rows,nominal,settings.experiment['fit'],flags['duration_s'],
                           rules['minimum_speed_mps'])
        start_values=[nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg,
                      nominal.inertia_kgm2/nominal.mass_kg]
        width=replay.tick(variant['window_s'])
        result=[]
        for tick,stage in stages.items():
            expire=terminal.get(tick)
            version=stage['version']
            current=receipts.get(version)
            if current:
                assert current['issued_tick']<tick
                assert tuple(current['clock_epoch_identity'])==rows[tick]['identity']
                held=[*current['theta'],current['rho']]
            else:
                assert version==0
                held=start_values
            assert int(params[tick]['raw_updates'])==version and rows[tick]['gate']
            assert [float(params[tick]['raw_'+k]) for k in ('Cf_m','Cr_m')]==held[:2]
            assert params[tick]['packet_sha256']==rows[tick]['sha']
            oldest=stage['oldest']
            assert oldest<tick-width<tick
            estimated=SimpleNamespace(theta=stage['theta'],stamp=tick,second=SimpleNamespace(first=tick-width))
            held_model=SimpleNamespace(theta=held,stamp=tick,second=estimated.second)
            last=expire['tick'] if expire else len(rows)-1
            first=paired_first(score,estimated,held_model,rows,last,flags,limits)
            terminal_check=None
            existing=(expire.get('witness') or expire.get('proof')) if expire else None
            if existing:
                terminal_check=compare_at(score,estimated,held_model,rows,last,limits)
                assert terminal_check and first is not None and first['stop_tick']<=last
                for key,value in existing['metrics'].items():
                    assert np.isclose(terminal_check['candidate'][key],value,rtol=1e-11,atol=1e-12)
                assert terminal_check['absolute_failed']==existing['failed_metrics']
            result.append(dict(case=case,stage_tick=tick,earliest_fit_source_tick=oldest,held_version=version,
                held_first_applied=(current['issued_tick']+1 if current else 0),candidate=stage['theta'],held=held,
                first=first,terminal=terminal_check,original_terminal=expire['reason'] if expire else 'open_at_end',
                original_end_tick=last,staged_packet_sha256=rows[tick]['sha'],restart=stage['restart']))
        path=out/'probes.json'
        prior.write_json(path,result)
    replay.check_hashes(hashes)
    prior.write_json(out/'sealed.json',dict(probe_sha256=prior.link.sha(path),source=str(source),
        source_seal_sha256=prior.link.sha(source/'capture-seal.json'),stage_count=len(result),
        paired_count=sum(r['first'] is not None for r in result),terminal_checks=sum(r['terminal'] is not None for r in result)))
    print('Paired',group,case,len(result),sum(r['first'] is not None for r in result),flush=True)


def run(root,group):
    _,_,_,_,subjects=study_context(root,group)
    files=fingerprints()
    locked=root/'locked-score.json'
    if group=='verification':
        lock=prior.read_json(locked)
        assert lock['development_seal_sha256']==prior.link.sha(root/'development-seal.json')
        assert lock['implementation']==files
    (root/group).mkdir(parents=True,exist_ok=False)
    with ThreadPoolExecutor(max_workers=3) as pool:
        jobs=[pool.submit(subprocess.run,[sys.executable,'-B','-X','utf8',str(Path(__file__).resolve()),
                         '--root',str(root),'--group',group,'--case',case],check=True) for case in subjects]
        for job in jobs:
            job.result()
    assert files==fingerprints()
    prior.write_json(root/(group+'-seal.json'),dict(implementation=files,locked_sha256=(
        prior.link.sha(locked) if group=='verification' else None),
        cases={case:prior.read_json(root/group/case/'sealed.json') for case in subjects}))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--group',choices=('development','verification'),required=True)
    p.add_argument('--case')
    a=p.parse_args()
    root=a.root.resolve()
    if a.case:
        extract(root,a.group,a.case)
    else:
        run(root,a.group)
