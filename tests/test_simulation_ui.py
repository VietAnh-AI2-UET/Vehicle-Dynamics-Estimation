"""Actual Dash integration, frozen-research parity and permanently locked M6."""
import base64,csv,json
from pathlib import Path

import numpy as np
import pytest

from script.app import layout,online
from script.app.__main__ import create_app
from script.app.callbacks import _states
from script.app.simulation_online import CHANNELS,run_simulation
from script.app.simulation_scoring import exact_references
from vde.parameter_rls import CorneringRLS

ROOT=Path(__file__).resolve().parents[1]
STUDY=ROOT/'data/state-b-guard-research/.internal-reports/simulation-estimates'
NOMINAL=ROOT/'data/ui-online-local/nominal-override.csv'


def upload(p):return ('data:text/csv;base64,'+base64.b64encode(p.read_bytes()).decode(),p.name)


def inputs(case='bank_grade',rate=100):
    name=case+'-s7801';d=STUDY/'heldout/datasets'/name
    if not (d/(name+'-ego.csv')).exists() or not NOMINAL.exists():
        pytest.skip('Local frozen-research artifacts are required for UI/research parity checks')
    return name,d,dict(ego=upload(d/(name+'-ego.csv')),gt=upload(d/(name+'-gt.csv')),
        truth=upload(d/(name+'-sim-truth.csv')),reference=upload(d/'vehicle-reference.csv'),
        measured=upload(d/'vehicle-measured.csv'),nominal=upload(NOMINAL),nominal_from_a=None,
        thresholds=online.Thresholds(),backend='simulation',imu_rate_hz=rate)


@pytest.fixture(scope='module')
def runs():
    out={}
    for case,rate in (('bank_grade',100),('bank_grade50',50),('ramp_grade',100),('cr_drop',100)):
        name,d,_=inputs(case,rate)
        out[case]=run_simulation(d/(name+'-ego.csv'),d/'vehicle-measured.csv',NOMINAL,'override',imu_rate_hz=rate)
    return out


@pytest.mark.parametrize('case',('bank_grade','bank_grade50','ramp_grade','cr_drop'))
def test_root_runtime_matches_frozen_research_values_quality_and_sources(runs,case):
    run=runs[case];name=case+'-s7801'
    with (STUDY/'heldout/captures'/name/'simulation.csv').open(newline='',encoding='utf-8') as f:expected=list(csv.DictReader(f))
    aliases=dict(r='yaw',b_r='yaw_bias',b_ax='ax_bias',b_ay='ay_bias')
    assert len(expected)==len(run['t'])
    for key in CHANNELS:
        ref=aliases.get(key,key)
        values=np.array([float(r[ref]) if r[ref] else np.nan for r in expected])
        np.testing.assert_array_equal(run[key],values)
        assert run['quality'][key]==[r[ref+'_quality'] for r in expected]
        for support in ('source_t','information_t','valid_until_t','variance'):
            got=np.array([np.nan if v is None else v for v in run['support'][key][support]])
            target=np.array([float(r[ref+'_'+support]) if r[ref+'_'+support] else np.nan for r in expected])
            np.testing.assert_array_equal(got,target)
    assert run['update_count']==0 and run['m6_locked']
    assert not run['gate'].any() and not run['updated'].any()
    assert np.unique(run['cf_m']).size==np.unique(run['cr_m']).size==1


def test_simulation_run_never_constructs_M6_and_displays_all_state_outputs(monkeypatch):
    def forbidden(*a,**kw):raise AssertionError('M6 must not be constructed in simulation mode')
    monkeypatch.setattr(CorneringRLS,'__init__',forbidden)
    _,_,kwargs=inputs();out=online.run_online(**kwargs)
    assert out.error==''
    assert [len(out.tabs[t].figures) for t in 'bce']==[4,4,4]
    rows={r['Parameter']:r for r in out.tabs['b'].rows}
    for key in ('φ_b','θ_g','b_ax','b_ay','a_y,corr'):
        assert rows[key]['Estimate'] not in ('Not estimated','Unavailable')
        assert rows[key]['Source t']!='—' and rows[key]['Lease until']!='—'
    assert 'M6 LOCKED' in out.tabs['b'].notice and 'M6 LOCKED' in out.tabs['c'].notice
    assert 'No T_driver' in out.tabs['e'].notice


def test_reference_files_do_not_change_estimates(monkeypatch):
    _,_,kwargs=inputs()
    a=online.run_online(**kwargs);b=online.run_online(**(kwargs|dict(gt=None,truth=None,reference=None)))
    assert a.error==b.error==''
    assert [(r['Parameter'],r['Estimate'],r['Quality'],r['Coverage %']) for r in a.tabs['b'].rows]==[
        (r['Parameter'],r['Estimate'],r['Quality'],r['Coverage %']) for r in b.tabs['b'].rows]
    assert all(r['Reference']=='No reference' and r['RMSE']=='—' for r in b.tabs['b'].rows)


def test_GT_is_parsed_only_after_runtime_finishes(monkeypatch):
    import script.app.simulation_online as runtime
    import script.app.simulation_scoring as scorer
    events=[];orig_run=runtime.run_simulation;orig_score=scorer.exact_references
    def observed_run(*a,**kw):
        out=orig_run(*a,**kw);events.append('runtime_finished');return out
    def observed_score(*a,**kw):
        assert events==['runtime_finished'];events.append('score');return orig_score(*a,**kw)
    monkeypatch.setattr(runtime,'run_simulation',observed_run);monkeypatch.setattr(scorer,'exact_references',observed_score)
    _,_,kwargs=inputs();assert online.run_online(**kwargs).error==''
    assert events==['runtime_finished','score']


def test_exact_reference_mapping_does_not_interpolate_or_call_roll_bank(tmp_path):
    gt=tmp_path/'gt.csv';gt.write_text('t,Ego lateral velocity,Ego yaw rate,Ego lateral acceleration,Ego roll\n0,1,180,2,5\n0.02,3,90,4,7\n',encoding='utf-8')
    refs,tiers,notes=exact_references(gt,None,np.array([0.,.01,.02]))
    assert refs['vy_ref'][0]==1. and np.isnan(refs['vy_ref'][1]) and refs['vy_ref'][2]==3.
    assert refs['r_ref'][0]==pytest.approx(np.pi)
    assert 'bank_ref' not in refs and any('body roll' in n for n in notes)
    assert 'b_ay_ref' not in refs and 'b_ax_ref' not in refs


def test_truth_without_GT_and_shifted_clock_have_explicit_reference_gaps(tmp_path):
    truth=tmp_path/'truth.csv';truth.write_text('t,bank_ref,grade_ref,b_ay_ref\n0.005,0.1,0.2,0.03\n0.015,0.1,0.2,0.03\n',encoding='utf-8')
    refs,tiers,notes=exact_references(None,truth,np.array([0.,.01,.02]))
    assert np.isnan(refs['bank_ref']).all() and any('not interpolated' in n for n in notes)
    assert tiers['bank_ref']=='Reference'


def test_missing_slope_keeps_bank_and_reports_unavailable_grade(tmp_path):
    name,d,kwargs=inputs()
    with (d/(name+'-ego.csv')).open(newline='',encoding='utf-8') as f:r=csv.DictReader(f);fields=r.fieldnames;data=list(r)
    for row in data:row['Road slope']=''
    p=tmp_path/'no-slope-ego.csv'
    with p.open('w',newline='',encoding='utf-8') as f:w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(data)
    out=online.run_online(**(kwargs|dict(ego=upload(p))))
    assert out.error==''
    rows={r['Parameter']:r for r in out.tabs['b'].rows}
    assert rows['θ_g']['Estimate']=='Unavailable' and rows['θ_g']['Coverage %']=='0.0'
    assert rows['φ_b']['Estimate']!='Unavailable'


def test_real_Dash_callback_new_default_mode_with_50Hz_replay():
    app=create_app();client=app.server.test_client();name,d,kwargs=inputs('bank_grade50',50)
    assert client.get('/').status_code==200
    serialized=json.dumps(client.get('/_dash-layout').get_json(), ensure_ascii=False)
    assert layout.ONLINE_BACKENDS['simulation'] in serialized and 'o-backend' in serialized and 'o-imu-rate' in serialized
    keys=[layout.upload_id('o',k,'file') for k,_,_ in layout.O_FILES]+['o-nominal-file']
    files={'o-ego-file':kwargs['ego'],'o-gt-file':kwargs['gt'],'o-truth-file':kwargs['truth'],
           'o-measured-file':kwargs['measured'],'o-nominal-file':kwargs['nominal']}
    state=[dict(id=s.component_id,property=s.component_property,
        value=files.get(s.component_id['index'],(None,None))[0 if s.component_property=='contents' else 1]) for s in _states(keys)]
    state += [dict(id='a-nominal',property='data',value=None),dict(id='o-backend',property='value',value='simulation'),
              dict(id='o-imu-rate',property='value',value=50)]
    state += [dict(id=tid,property='value',value=v) for tid,_,v in layout.O_THRESHOLDS]
    key=next(k for k in app.callback_map if 'b-plot-0.figure' in k)
    response=client.post('/_dash-update-component',json=dict(output=key,
        outputs=[dict(id=o.split('.')[0],property=o.split('.')[1]) for o in key.strip('.').split('...')],
        inputs=[dict(id='o-run',property='n_clicks',value=1)],state=state,changedPropIds=['o-run.n_clicks']))
    assert response.status_code==200
    data=response.get_json()['response']
    assert data['b-error']['children'] in ('',None) and 'M6 LOCKED' in data['c-notice']['children']
    table=json.dumps(data['b-table']['children'],ensure_ascii=False)
    assert 'Not estimated' not in table and all(s in table for s in ('φ_b','θ_g','b_ax','b_ay','a_y,corr','Target','Status'))
    assert 'Lease until' not in table and 'Quality' not in table


def test_new_mode_rejects_invalid_replay_rate():
    _,_,kwargs=inputs()
    assert 'IMU rate' in online.run_online(**(kwargs|dict(imu_rate_hz=75))).error


def test_moving_start_keeps_uncalibrated_bank_and_biases_unavailable(tmp_path):
    name,d,kwargs=inputs()
    with (d/(name+'-ego.csv')).open(newline='',encoding='utf-8') as f:
        reader=csv.DictReader(f);fields=reader.fieldnames;data=list(reader)
    # Explicit adversarial acquisition declaration: no stationary calibration.
    for row in data:
        row['Standstill']='0'
    p=tmp_path/'moving-no-calibration.csv'
    with p.open('w',newline='',encoding='utf-8') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(data)
    out=online.run_online(**(kwargs|dict(ego=upload(p),gt=None,truth=None)))
    assert out.error==''
    rows={r['Parameter']:r for r in out.tabs['b'].rows}
    for key in ('φ_b','b_r','b_ax','b_ay','a_y,corr'):
        assert rows[key]['Estimate']=='Unavailable'
        assert rows[key]['Coverage %']=='0.0'
        assert rows[key]['Source t']==rows[key]['Lease until']=='—'
    assert rows['θ_g']['Estimate']!='Unavailable'
    assert 'M6 LOCKED' in out.tabs['c'].notice


def test_threshold_controls_follow_selected_backend_over_HTTP():
    app=create_app();client=app.server.test_client()
    key=next(k for k in app.callback_map if 'o-gate-ay.disabled' in k)
    for backend,disabled in (('simulation',[True,True,False,False]),('legacy',[False]*4)):
        response=client.post('/_dash-update-component',json=dict(output=key,
            outputs=[dict(id=tid,property='disabled') for tid,_,_ in layout.O_THRESHOLDS],
            inputs=[dict(id='o-backend',property='value',value=backend)],state=[],changedPropIds=['o-backend.value']))
        assert response.status_code==200
        values=response.get_json()['response']
        assert [values[tid]['disabled'] for tid,_,_ in layout.O_THRESHOLDS]==disabled
