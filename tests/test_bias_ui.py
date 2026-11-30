"""Research-source parity, current validity and the real Dash comparison contract."""
import csv
import hashlib
import json

import numpy as np
import pytest

from script.app import bias_view, layout, online
from script.app.__main__ import create_app
from script.app.callbacks import _states
from script.app.simulation_online import run_simulation
from script.app.simulation_scoring import exact_references
from tests.test_simulation_ui import ROOT, NOMINAL, upload
from vde.parameter_rls import CorneringRLS

STUDY = ROOT / 'data/state-b-guard-research/.internal-reports/ay-bias-pilot/heldout'


def dataset(case):
    name = case + '-s8601'
    folder = STUDY / 'datasets' / name
    if not (folder / (name + '-ego.csv')).exists() or not NOMINAL.exists():
        pytest.skip('Local frozen bias research artifacts are required for parity checks')
    return name, folder


def inputs(case='combined_drift', rate=100):
    name, d = dataset(case)
    return dict(ego=upload(d / (name + '-ego.csv')), gt=upload(d / (name + '-gt.csv')),
        truth=upload(d / (name + '-sim-truth.csv')), reference=upload(d / 'vehicle-reference.csv'),
        measured=upload(d / 'vehicle-measured.csv'), nominal=upload(NOMINAL), nominal_from_a=None,
        thresholds=online.Thresholds(), backend='bias_comparison', imu_rate_hz=rate)


@pytest.fixture(scope='module')
def runs():
    result = {}
    # A failure here also catches accidental M6 construction by the file bridge.
    patch = pytest.MonkeyPatch()
    def forbidden(*a, **kw):
        raise AssertionError('M6 cannot be constructed in bias comparison')
    patch.setattr(CorneringRLS, '__init__', forbidden)
    try:
        for case, rate in (('combined_drift', 100), ('imu50_step', 50)):
            name, d = dataset(case)
            result[case] = run_simulation(d / (name + '-ego.csv'), d / 'vehicle-measured.csv',
                NOMINAL, 'override', imu_rate_hz=rate, bias_comparison=True)
    finally:
        patch.undo()
    return result


def test_runtime_sources_match_validated_frozen_research():
    for name in ('online_bias_pilot.py', 'ay_bias_pilot.py'):
        original = ROOT / 'data/state-b-guard-research/vde' / name
        if not original.exists():
            pytest.skip('Local frozen source required for exact provenance check')
        assert hashlib.sha256((ROOT / 'vde' / name).read_bytes()).digest() == hashlib.sha256(original.read_bytes()).digest()


@pytest.mark.parametrize('case', ('combined_drift', 'imu50_step'))
def test_every_bias_and_AY_support_match_frozen_capture(runs, case):
    run = runs[case]
    name, _ = dataset(case)
    expected = list(csv.DictReader((STUDY / 'captures' / name / 'bay.csv').open()))
    got = run['research_biases']
    assert len(expected) == len(run['t'])
    for key, column in (('b_r', 'br'), ('b_ax', 'ax'), ('b_ay', 'bay')):
        np.testing.assert_array_equal(got['values'][key],
            [float(r[column]) if r[column] else np.nan for r in expected])
    for p, r, identity, t in zip(got['points']['b_ay'], expected, got['identity'], run['t']):
        assert identity[0].cycle_id == int(r['cycle']) and identity[1] == int(r['m3_epoch'])
        assert identity[0].sensor_epoch == int(r['sensor_epoch']) and identity[2] == t == float(r['t'])
        assert identity[0].session_id == name + '-ego' and identity[3] == name + '-ego'
        assert p.quality == r['bay_quality'] and p.reason == r['reason']
        for attr, col in (('variance', 'bay_variance'), ('source_t', 'source_t'),
                          ('information_t', 'information_t'), ('valid_until_t', 'valid_until_t')):
            assert getattr(p, attr) == (float(r[col]) if r[col] else None)
        assert [list(s) for s in p.support] == json.loads(r['support'])
        if p.available:
            assert p.information_t <= p.source_t <= t <= p.valid_until_t and p.evidence
    preview = json.loads((STUDY / 'captures' / name / 'preview.json').read_text())
    for t, packet in preview.items():
        k = int(round(float(t) * 100))
        for key, field in (('b_r', 'yaw_bias'), ('b_ax', 'ax_bias')):
            point = got['points'][key][k]
            wanted = packet['accepted_biases'][field]
            assert all(getattr(point, attr) == wanted[attr] for attr in
                       ('value', 'variance', 'quality', 'source_t', 'information_t', 'valid_until_t', 'reason', 'updated'))
    assert got['last_packet']['applied_to_m3'] is False
    assert got['last_packet']['learning_allowed'] is False
    assert run['m6_locked'] and run['update_count'] == 0 and not run['updated'].any()


def test_50Hz_holds_all_IMU_sources_and_does_not_publish_fake_updates(runs):
    got = runs['imu50_step']['research_biases']
    for key in ('ax', 'ay', 'gyro'):
        source = np.array(got['input_sources'][key])
        np.testing.assert_array_equal(source[1::2], source[:-1:2])
    for point in got['points']['b_ay'][1::2]:
        assert not point.updated
        assert point.quality != 'tracking'


def test_comparison_scores_use_paired_timestamps_and_label_baseline(runs):
    run = runs['combined_drift']
    name, d = dataset('combined_drift')
    refs, tiers, notes = exact_references(d / (name + '-gt.csv'), d / (name + '-sim-truth.csv'), run['t'])
    for key, ref, scale, _ in bias_view.CHANNELS:
        m = bias_view.metrics(run, refs, key, ref, scale)
        common = np.isfinite(run[key]) & np.isfinite(run['research_biases']['values'][key]) & np.isfinite(refs[ref])
        assert m['common_n'] == int(common.sum())
        assert m['baseline_rmse'] == pytest.approx(np.sqrt(np.mean((run[key][common] - refs[ref][common]) ** 2)) * scale)
    rows = bias_view.state_table(run, refs, tiers)
    assert len(rows) == 12 and all(r['Scope'] == 'Online research' for r in rows[:3])
    assert all(r['Scope'] == 'M3 baseline' for r in rows[3:])
    assert all(r['Std (1σ)'] != '—' and r['Evidence'] is not None for r in rows[:3])
    assert len(bias_view.state_figures(run, refs)) == 4
    assert 'NOT applied to M3' in bias_view.notice(run, notes)


def test_real_HTTP_callback_and_GT_after_runtime_without_reference_feedback(monkeypatch, runs):
    import script.app.simulation_online as runtime
    import script.app.simulation_scoring as scoring
    events = []
    def observed_run(*a, **kw):
        assert kw['bias_comparison'] is True
        events.append('runtime_finished')
        return runs['combined_drift']
    original = scoring.exact_references
    def observed_score(*a, **kw):
        assert events[-1] == 'runtime_finished'
        events.append('score')
        return original(*a, **kw)
    monkeypatch.setattr(runtime, 'run_simulation', observed_run)
    monkeypatch.setattr(scoring, 'exact_references', observed_score)
    app = create_app()
    client = app.server.test_client()
    assert 'bias_comparison' in json.dumps(client.get('/_dash-layout').get_json())
    kwargs = inputs()
    keys = [layout.upload_id('o', k, 'file') for k, _, _ in layout.O_FILES] + ['o-nominal-file']
    files = {'o-' + k + '-file': kwargs[k] for k in ('ego', 'gt', 'truth', 'reference', 'measured', 'nominal')}
    state = [dict(id=s.component_id, property=s.component_property,
        value=files.get(s.component_id['index'], (None, None))[0 if s.component_property == 'contents' else 1])
        for s in _states(keys)]
    state += [dict(id='a-nominal', property='data', value=None),
              dict(id='o-backend', property='value', value='bias_comparison'),
              dict(id='o-imu-rate', property='value', value=100)]
    state += [dict(id=tid, property='value', value=v) for tid, _, v in layout.O_THRESHOLDS]
    key = next(k for k in app.callback_map if 'b-plot-0.figure' in k)
    response = client.post('/_dash-update-component', json=dict(output=key,
        outputs=[dict(id=o.split('.')[0], property=o.split('.')[1]) for o in key.strip('.').split('...')],
        inputs=[dict(id='o-run', property='n_clicks', value=1)], state=state, changedPropIds=['o-run.n_clicks']))
    assert response.status_code == 200
    data = response.get_json()['response']
    assert data['b-error']['children'] in ('', None)
    assert 'M6 LOCKED' in data['c-notice']['children'] and 'NOT applied to M3' in data['b-notice']['children']
    assert 'Contract / sources' not in json.dumps(data['b-table'])  # tab (b) hides diagnostic columns
    a = online.run_online(**kwargs)
    b = online.run_online(**(kwargs | dict(gt=None, truth=None, reference=None)))
    assert a.error == b.error == ''
    columns = ('Parameter', 'Estimate', 'Quality', 'Coverage %', 'Source t', 'Lease until')
    assert [[r[k] for k in columns] for r in a.tabs['b'].rows] == [[r[k] for k in columns] for r in b.tabs['b'].rows]
    assert all(r['RMSE'] == '—' for r in b.tabs['b'].rows)
    assert events == ['runtime_finished', 'score'] * 3


def test_missing_current_AY_stays_unknown_in_table_and_plot(tmp_path):
    name, d = dataset('combined_drift')
    with (d / (name + '-ego.csv')).open(newline='') as f:
        reader = csv.DictReader(f)
        fields = reader.fieldnames
        data = [row for row in reader if float(row['t']) <= 30.]
    for row in data:
        if float(row['t']) >= 25.:
            row['Lateral acceleration, raw'] = ''
    ego = tmp_path / 'missing-current-AY.csv'
    with ego.open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(data)
    run = run_simulation(ego, d / 'vehicle-measured.csv', NOMINAL, 'override', bias_comparison=True)
    assert np.isfinite(run['research_biases']['values']['b_ay'][run['t'] < 25.]).any()
    assert np.isnan(run['research_biases']['values']['b_ay'][run['t'] >= 25.]).all()
    row = bias_view.state_table(run, {}, {})[2]
    assert row['Estimate'] == 'Unavailable' and row['Quality'] == 'unavailable'
    assert row['Std (1σ)'] == row['Source t'] == row['Lease until'] == '—'
    assert float(row['Coverage %']) > 0  # Current snapshot must not resurrect the last valid value.
