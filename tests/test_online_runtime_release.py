"""Portable release checks: tracked simulator only, no ignored research artifacts."""
import base64
import csv
import json
from pathlib import Path
import shutil

import numpy as np
import pytest
import yaml

from script.app import layout, online
from script.app.__main__ import create_app
from script.app.callbacks import _states
from script.app.simulation_online import run_simulation
from script.sim.run import run as simulate
from vde.parameter_rls import CorneringRLS

ROOT = Path(__file__).resolve().parents[1]


def upload(path):
    return 'data:text/csv;base64,' + base64.b64encode(path.read_bytes()).decode(), path.name


@pytest.fixture(scope='module')
def portable(tmp_path_factory):
    folder = tmp_path_factory.mktemp('online-release')
    source = ROOT / 'script/sim/configs'
    config = yaml.safe_load((source / 'straight.yaml').read_text(encoding='utf-8'))
    config.update(seed=8501, duration_s=16.)
    config['scenario'].update(v_start_kmh=54., v_end_kmh=54., standstill_s=0.)
    config_path = folder / 'portable.yaml'
    config_path.write_text(yaml.safe_dump(config), encoding='utf-8')
    shutil.copyfile(source / 'vehicle-true.csv', folder / 'vehicle-true.csv')
    (folder / 'portable-disturbance.csv').write_text(
        't,bank_deg,grade_pct,b_r_degs,b_ax,b_ay,Cf_scale,Cr_scale,m_add_kg,T_hands_Nm\n'
        '0,0,0,0.3,0.02,0.05,1,1,0,0\n'
        '6,2,3,0.3,0.02,0.05,1,1,0,0\n'
        '10,2,3,0.6,0.12,0.35,1,1,0,0\n', encoding='utf-8')
    simulate(config_path, folder / 'output')
    nominal = folder / 'nominal.csv'
    # Declared nominal input, never derived from the truth/reference file.
    nominal.write_text('parameter,value\nCf0,80000\nCr0,90000\nIz,2800\n', encoding='utf-8')
    return folder / 'output/portable', nominal


def inputs(portable):
    folder, nominal = portable
    return dict(ego=upload(folder / 'portable-ego.csv'), gt=upload(folder / 'portable-gt.csv'),
        truth=upload(folder / 'portable-sim-truth.csv'), reference=upload(folder / 'vehicle-reference.csv'),
        measured=upload(folder / 'vehicle-measured.csv'), nominal=upload(nominal), nominal_from_a=None,
        thresholds=online.Thresholds(), backend='integrated')


@pytest.mark.parametrize('rate', (50, 100))
def test_portable_runtime_consumes_joint_bias_with_original_support(portable, monkeypatch, rate):
    def forbidden(*a, **kw):
        raise AssertionError('M6 cannot be constructed for integrated verification')
    monkeypatch.setattr(CorneringRLS, '__init__', forbidden)
    folder, nominal = portable
    result = run_simulation(folder / 'portable-ego.csv', folder / 'vehicle-measured.csv',
        nominal, 'override', integrated=True, imu_rate_hz=rate)
    good = np.isfinite(result['b_ay'])
    assert good.any() and np.isfinite(result['ay_corr'][good]).all()
    assert result['m6_locked'] and result['update_count'] == 0
    assert not result['gate'].any() and not result['updated'].any()
    packet = result['last_packet']
    assert dict(packet['bias_consumption'])['b_ay'] == 'joint_M3_posterior_and_ay_corr'
    if packet['posterior']['state'] and packet['state']['ay_bias_mps2'] is not None:
        assert packet['state']['ay_bias_mps2'] == packet['posterior']['state'][3]
    source = np.array([s if s is not None else np.nan for s in result['support']['ay_corr']['source_t']])
    if rate == 50:
        mask = good & (np.arange(len(good)) % 2 == 1)
        np.testing.assert_allclose(source[mask], result['t'][mask] - .01)
    assert packet['correction_covariance_kind'].startswith('upper_bound')


def test_portable_reference_is_read_after_runtime_and_cannot_change_estimates(portable, monkeypatch):
    import script.app.simulation_online as runtime
    import script.app.simulation_scoring as scorer
    events = []
    original_run, original_score = runtime.run_simulation, scorer.exact_references
    def replay(*args, **kwargs):
        result = original_run(*args, **kwargs)
        events.append('runtime_finished')
        return result
    def score(*args, **kwargs):
        assert events[-1] == 'runtime_finished'
        events.append('score')
        return original_score(*args, **kwargs)
    monkeypatch.setattr(runtime, 'run_simulation', replay)
    monkeypatch.setattr(scorer, 'exact_references', score)
    kwargs = inputs(portable)
    a = online.run_online(**kwargs)
    b = online.run_online(**(kwargs | dict(gt=None, truth=None, reference=None)))
    assert a.error == b.error == ''
    fields = ('Parameter', 'Estimate', 'Quality', 'Coverage %', 'Source t', 'Lease until')
    assert [[r[k] for k in fields] for r in a.tabs['b'].rows] == [[r[k] for k in fields] for r in b.tabs['b'].rows]
    assert all(r['RMSE'] == '—' for r in b.tabs['b'].rows)
    assert events == ['runtime_finished', 'score'] * 2


def test_portable_missing_current_AY_does_not_resurrect_last_value(portable, tmp_path):
    folder, nominal = portable
    with (folder / 'portable-ego.csv').open(newline='', encoding='utf-8') as f:
        reader = csv.DictReader(f); fields = reader.fieldnames; rows = list(reader)
    for row in rows:
        if float(row['t']) >= 12.:
            row['Lateral acceleration, raw'] = ''
    path = tmp_path / 'missing-AY.csv'
    with path.open('w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=fields); writer.writeheader(); writer.writerows(rows)
    out = online.run_online(**(inputs(portable) | dict(ego=upload(path), gt=None, truth=None, reference=None)))
    assert not out.error
    row = next(r for r in out.tabs['b'].rows if r['Parameter'] == 'b_ay')
    assert row['Estimate'] == 'Unavailable' and row['Quality'] == 'Unavailable'
    assert float(row['Coverage %']) > 0 and row['Std (1σ)'] == '—'


def test_portable_integrated_Dash_callback_over_HTTP(portable):
    app = create_app(); client = app.server.test_client(); kwargs = inputs(portable)
    assert client.get('/').status_code == 200
    keys = [layout.upload_id('o', k, 'file') for k, _, _ in layout.O_FILES] + ['o-nominal-file']
    files = {'o-' + k + '-file': kwargs[k] for k in ('ego', 'gt', 'truth', 'reference', 'measured', 'nominal')}
    states = [dict(id=s.component_id, property=s.component_property,
        value=files.get(s.component_id['index'], (None, None))[0 if s.component_property == 'contents' else 1]) for s in _states(keys)]
    states += [dict(id='a-nominal', property='data', value=None),
        dict(id='o-backend', property='value', value='integrated'), dict(id='o-imu-rate', property='value', value=50)]
    states += [dict(id=tid, property='value', value=value) for tid, _, value in layout.O_THRESHOLDS]
    key = next(k for k in app.callback_map if 'b-plot-0.figure' in k)
    response = client.post('/_dash-update-component', json=dict(output=key,
        outputs=[dict(id=o.split('.')[0], property=o.split('.')[1]) for o in key.strip('.').split('...')],
        inputs=[dict(id='o-run', property='n_clicks', value=1)], state=states, changedPropIds=['o-run.n_clicks']))
    assert response.status_code == 200
    result = response.get_json()['response']
    assert result['b-error']['children'] in ('', None)
    assert 'same joint posterior' in result['b-notice']['children'] and 'M6 LOCKED' in result['c-notice']['children']
    assert 'Sources / consumption' not in json.dumps(result['b-table'])  # tab (b) hides diagnostic columns
