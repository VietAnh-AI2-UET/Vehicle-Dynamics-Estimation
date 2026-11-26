"""Measure paired errors and the declared ten-point score after sealing motion traces."""

import argparse
from collections import Counter
import csv
import gzip
from pathlib import Path

import numpy as np

from motion import CHANNELS, MODES
from replay_motion import configuration, paired, previous_plans, prior
from run_motion import verify_hashes


def predictions(folder):
    with gzip.open(folder/'trace.csv.gz','rt',encoding='utf-8',newline='') as f:
        return list(csv.DictReader(f))


def assess(truth, values, eligible, gate, plan):
    denominator = int(gate.sum())
    count = int(eligible.sum())
    results = {}
    if count:
        peak = np.max(abs(truth[eligible]),axis=0)
        base = np.sqrt(np.mean((values['nominal'][eligible]-truth[eligible])**2,axis=0))
        for mode,y in values.items():
            residual = y[eligible]-truth[eligible]
            rms = np.sqrt(np.mean(residual**2,axis=0))
            results[mode] = {}
            for i,key in enumerate(CHANNELS):
                normalized = float(100*rms[i]/peak[i]) if peak[i]>0 else None
                gain = float(100*(1-rms[i]/base[i])) if base[i]>0 and peak[i]>0 else None
                results[mode][key] = dict(rmse=float(rms[i]),peak=float(peak[i]),error_pct=normalized,
                    improvement_pct=gain,meets_5pct=bool(normalized is not None and normalized<=plan['max_output_error_pct']),
                    material_gain=bool(gain is not None and gain>=plan['minimum_material_gain_pct']))
    return dict(open_frames=denominator,common_frames=count,coverage=count/denominator if denominator else None,
                identical_mask=True,metrics=results)


def rate(cases, mode, plan):
    cell_count = len(cases)*len(CHANNELS)
    assert cell_count
    metrics = [case['metrics'].get(mode,{}).get(channel,{}) for case in cases for channel in CHANNELS]
    targets = sum(cell.get('meets_5pct',False) for cell in metrics)
    gains = sum(cell.get('material_gain',False) for cell in metrics)
    covered = sum((case['coverage'] or 0.)>=plan['minimum_common_coverage'] for case in cases)
    weights = plan['points']
    parts = dict(target=weights['target']*targets/cell_count,gain=weights['gain']*gains/cell_count,
                 coverage=weights['coverage']*covered/len(cases))
    return dict(points=sum(parts.values()),components=parts,met_target=targets,materially_improved=gains,
                total_cells=cell_count,covered_cases=covered,total_cases=len(cases))


def score_case(path, source, label, plan, baseline):
    capture = prior.read_json(source/'capture-seal.json')
    data = Path(capture['data'])
    rows = predictions(path)
    stamp = np.array([float(row['t']) for row in rows])
    gate = np.array([row['gate_open']=='True' for row in rows])
    good = np.array([row['score_valid']=='True' for row in rows])
    seq = np.array([int(row['applied_version']) for row in rows])
    receipts = [i for i,row in enumerate(rows) if row['accepted_version']]
    # Arrival frame publishes the old version. The next frame uses the new one
    # on these single-identity archives, even if its motion is unavailable.
    assert all(str(seq[i])!=rows[i]['accepted_version'] for i in receipts)
    assert all(str(seq[i+1])==rows[i]['accepted_version'] for i in receipts if i+1<len(seq))
    assert all(float(row['applied_source_t'])<float(row['t']) for row in rows if row['applied_source_t'])
    names = (*MODES,'B')
    values = {name:np.array([[float(row[name+'_'+key]) if row[name+'_'+key] else np.nan for key in CHANNELS]
                            for row in rows]) for name in names}
    assert all(np.isfinite(value[good]).all() for value in values.values())
    before = good & (seq==0)
    assert all(np.array_equal(values[mode][before],values['nominal'][before]) for mode in MODES)
    gt = prior.table(data/(data.name+'-gt.csv'))
    assert np.array_equal(stamp,[float(r['t']) for r in gt])
    truth = np.array([[np.deg2rad(float(r['Ego yaw rate'])),float(r['Ego lateral velocity']),
                      float(r['Ego lateral acceleration'])] for r in gt])
    result = dict(case=label['case'],policy=label['policy'],frames=len(rows),receipts=len(receipts),point=label['point'],
        trace=str(path/'trace.csv.gz'),blinded_sources_checked=True,
        maximum_held_parameter_age_s=max((float(r['applied_age_s']) for r in rows if r['applied_age_s']),default=None))
    if 'event' not in label['point']:
        spec = next(c for c in baseline['cases'] if c['name']==label['case'])
        low,high = spec['straight_window']
        straight = (low<=stamp)&(stamp<=high)
        assert np.ptp(stamp[straight])>=60. and not gate[straight].any()
        assert not any(straight[i] for i in receipts) and len(set(seq[straight]))==1
        return dict(result,straight=dict(duration_s=float(np.ptp(stamp[straight])),updates_in_scope=0,
            initial_version=int(seq[straight][0]),open_frames=0,hold=True))

    event = label['point']['event']['t']
    detected = label['point']['profile']['detection_t']
    post = stamp>=event
    outcome = {}
    for scope,mask in {'all_open':gate,'post_event':gate&post,
                       'post_detection':gate&post&(stamp>=detected if detected is not None else False)}.items():
        valid = good&mask
        outcome[scope] = assess(truth,values,valid,mask,plan)
        outcome[scope]['unavailable_reasons'] = dict(Counter(row['reason'] for row,m,v in zip(rows,mask,valid)
                                                                 if m and not v))
    return dict(result,event_s=event,scores=outcome)


def main(root):
    plan,original = configuration()
    frozen = prior.read_json(root/'frozen.json')
    assert plan==frozen['protocol'] and frozen['workspace']==paired.workspace_snapshot()
    verify_hashes(frozen['files'])
    sealed = prior.read_json(root/'all-traces-sealed.json')
    assert set(sealed)==set(plan['cases'])
    assert all(prior.link.sha(root/k/'trace.csv.gz')==v['sha256'] for k,v in sealed.items())
    # This is the first read of hold-out outcomes or truth by the new experiment.
    labels = prior.read_json(original/'summary.json')['cases']
    baseline = previous_plans()[3]
    def label_path(label):
        return ('controls/'+label['case'] if label['policy']=='regression'
                else f"seed-{label['case']['seed']}/{label['policy']}")
    indexed = {label_path(r):r for r in labels}
    assert set(indexed)==set(sealed)
    runs = [score_case(root/case,original/case,indexed[case],plan,baseline) for case in plan['cases']]
    cases = [r['scores']['post_event'] for r in runs if 'scores' in r]
    assert len(cases)==5
    grades = {mode:rate(cases,mode,plan) for mode in (*MODES,'B')}
    verify_hashes(frozen['files'])
    assert frozen['workspace']==paired.workspace_snapshot()
    assert all(prior.link.sha(root/k/'trace.csv.gz')==v['sha256'] for k,v in sealed.items())
    prior.write_json(root/'summary.json',dict(runs=runs,primary='learned',grades=grades,
        frames=sum(r['frames'] for r in runs),causal_arrivals=sum(r['receipts'] for r in runs),
        sealed_before_scoring=True,upstream_updates=0,UI_M6_locked=True))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    main(parser.parse_args().output.resolve())
