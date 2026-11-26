"""Small integration regression: exact research parity, actual consumption and HTTP."""
import csv
import json

import numpy as np
import pytest

from script.app import integrated_view, layout, online
from script.app.__main__ import create_app
from script.app.callbacks import _states
from script.app.simulation_online import CHANNELS, run_simulation
from script.app.simulation_scoring import exact_references
from tests.test_bias_ui import dataset, inputs
from tests.test_simulation_ui import ROOT, NOMINAL
from vde.parameter_rls import CorneringRLS

CAPTURES = ROOT / 'data/state-b-guard-research/.internal-reports/integrated-state-targeted'


@pytest.fixture(scope='module')
def runs():
    result = {}
    patch = pytest.MonkeyPatch()
    def forbidden(*a, **kw):
        raise AssertionError('M6 must remain unconstructed')
    patch.setattr(CorneringRLS, '__init__', forbidden)
    try:
        for case, rate in (('combined_drift', 100), ('imu50_step', 50)):
            name, d = dataset(case)
            result[case] = run_simulation(d / (name + '-ego.csv'), d / 'vehicle-measured.csv',
                NOMINAL, 'override', imu_rate_hz=rate, integrated=True)
    finally:
        patch.undo()
    return result


@pytest.mark.parametrize('case', ('combined_drift', 'imu50_step'))
def test_lateral_gyro_and_grade_channels_match_targeted_research(runs, case):
    name, _ = dataset(case)
    path = CAPTURES / name / 'capture.csv'
    if not path.exists():
        pytest.skip('Local targeted research capture required')
    expected = list(csv.DictReader(path.open(newline='', encoding='utf-8')))
    run = runs[case]
    aliases = dict(r='yaw', b_r='yaw_bias', b_ax='ax_bias', b_ay='ay_bias')
    for key in CHANNELS.keys() - {"b_ax"}:
        ref = aliases.get(key, key)
        np.testing.assert_array_equal(run[key], [float(r[ref]) if r[ref] else np.nan for r in expected])
        assert run['quality'][key] == [r[ref + '_quality'] for r in expected]
        for attr in ('source_t', 'information_t', 'valid_until_t', 'variance'):
            np.testing.assert_array_equal(
                [v if v is not None else np.nan for v in run['support'][key][attr]],
                [float(r[ref + '_' + attr]) if r[ref + '_' + attr] else np.nan for r in expected])
    packet = run['last_packet']
    x = packet['posterior']['state']
    assert packet['state']['ay_bias_mps2'] == x[3] and packet['state']['vy_mps'] == x[0]
    assert packet['state']['gravity_mps2'] == x[2]
    assert packet['backend'] == 'integrated' and 'research_biases' not in run
    assert packet['adaptation']['locked'] and packet['adaptation']['update_count'] == 0
    assert dict(packet['bias_consumption'])['b_ay'] == 'joint_M3_posterior_and_ay_corr'
    assert packet['correction_covariance_kind'].startswith('upper_bound')


def test_integrated_table_has_no_separate_research_rows_and_shows_actual_methods(runs):
    run = runs['combined_drift']
    name, d = dataset('combined_drift')
    refs, tiers, notes = exact_references(d / (name + '-gt.csv'), d / (name + '-sim-truth.csv'), run['t'])
    rows = integrated_view.state_table(run, refs, tiers)
    assert len(rows) == 11 and len(integrated_view.state_figures(run, refs)) == 4
    assert not any('Scope' in r for r in rows)
    selected = {r['Parameter']: r for r in rows}
    assert selected['b_ay']['Quality'] == 'Online tracking'
    assert selected['θ_g']['Method'] == 'ECU slope → angle → LPF'
    assert 'Diagnostic' in selected['gyro − b_r']['Method']
    assert selected['a_x,corr']['RMSE'] != '—'
    notice = integrated_view.notice(run, notes)
    assert 'same joint posterior' in notice and 'M6 LOCKED' in notice and 'upper bounds' in notice


def test_real_HTTP_integrated_option_and_GT_is_scoring_only(monkeypatch, runs):
    import script.app.simulation_online as runtime
    import script.app.simulation_scoring as scoring
    events = []
    def replay(*a, **kw):
        assert kw['integrated'] is True
        events.append('finished')
        return runs['combined_drift']
    original = scoring.exact_references
    def score(*a, **kw):
        assert events[-1] == 'finished'
        events.append('score')
        return original(*a, **kw)
    monkeypatch.setattr(runtime, 'run_simulation', replay)
    monkeypatch.setattr(scoring, 'exact_references', score)
    app = create_app(); client = app.server.test_client()
    def find(component, wanted):
        if isinstance(component, dict):
            if component.get('props', {}).get('id') == wanted: return component['props']
            for value in component.values():
                found = find(value, wanted)
                if found: return found
        elif isinstance(component, list):
            for child in component:
                found = find(child, wanted)
                if found: return found
    backend = find(client.get('/_dash-layout').get_json(), 'o-backend')
    assert backend['value'] == 'integrated'
    assert 'continuous' in {option['value'] for option in backend['options']}
    kwargs = inputs() | dict(backend='integrated')
    keys = [layout.upload_id('o', k, 'file') for k, _, _ in layout.O_FILES] + ['o-nominal-file']
    files = {'o-' + k + '-file': kwargs[k] for k in ('ego', 'gt', 'truth', 'reference', 'measured', 'nominal')}
    state = [dict(id=s.component_id, property=s.component_property,
        value=files.get(s.component_id['index'], (None, None))[0 if s.component_property == 'contents' else 1]) for s in _states(keys)]
    state += [dict(id='a-nominal', property='data', value=None), dict(id='o-backend', property='value', value='integrated'),
              dict(id='o-imu-rate', property='value', value=100)]
    state += [dict(id=tid, property='value', value=v) for tid, _, v in layout.O_THRESHOLDS]
    key = next(k for k in app.callback_map if 'b-plot-0.figure' in k)
    response = client.post('/_dash-update-component', json=dict(output=key,
        outputs=[dict(id=o.split('.')[0], property=o.split('.')[1]) for o in key.strip('.').split('...')],
        inputs=[dict(id='o-run', property='n_clicks', value=1)], state=state, changedPropIds=['o-run.n_clicks']))
    assert response.status_code == 200
    actual = response.get_json()['response']
    assert actual['b-error']['children'] in ('', None) and 'M6 LOCKED' in actual['c-notice']['children']
    a = online.run_online(**kwargs)
    b = online.run_online(**(kwargs | dict(gt=None, truth=None, reference=None)))
    assert not a.error and not b.error
    fields = ('Parameter', 'Estimate', 'Quality', 'Coverage %', 'Source t', 'Lease until')
    assert [[r[k] for k in fields] for r in a.tabs['b'].rows] == [[r[k] for k in fields] for r in b.tabs['b'].rows]
    assert all(r['RMSE'] == '—' for r in b.tabs['b'].rows)
    assert events == ['finished', 'score'] * 3
