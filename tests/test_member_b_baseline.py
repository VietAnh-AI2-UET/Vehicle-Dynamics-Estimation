"""Executable baseline, causal outputs, failure/freeze separation and replay."""

import csv
import hashlib
import json
from pathlib import Path
import shutil

import pytest

from benchmarks.member_b_baseline import FAULT_CYCLE, TRACE_COLUMNS, main


@pytest.fixture(scope='module')
def demo(tmp_path_factory):
    output = tmp_path_factory.mktemp('mb2') / 'demo'
    main(['demo', '--output', str(output)])
    return output


def read_json(path):
    return json.loads(path.read_text(encoding='utf-8'))


def rows(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def replay_args(inputs, output):
    return ['replay', '--ego', str(inputs / 'straight-ego.csv'),
            '--measured', str(inputs / 'vehicle-measured.csv'),
            '--nominal', str(inputs / 'nominal-set.csv'),
            '--manifest', str(inputs / 'manifest.json'), '--settings', str(inputs / 'settings.json'),
            '--output', str(output)]


def fingerprint(directory):
    return {str(path.relative_to(directory)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in directory.rglob('*') if path.is_file()}


def test_demo_runs_actual_updates_and_records_config(demo):
    summary = read_json(demo / 'summary.json')
    assert summary['status'] == 'completed' and all(summary['checks'].values())
    integrated = summary['runs']['integrated']
    assert integrated['counts']['cycles'] == 1501
    assert integrated['counts']['m6_updates'] == 538
    assert integrated['first_update_t'] == 5.19
    assert integrated['exact_freeze_on_every_skip']
    assert integrated['m5_config']['richness']['min_variation'] == .1
    assert integrated['rls_config']['forgetting'] == .99
    assert summary['unsupported_states'] == ['bank', 'grade', 'ax_bias', 'ay_bias']


def test_trace_schema_unknown_states_and_current_identity(demo):
    trace = rows(demo / 'integrated.csv')
    assert tuple(trace[0]) == TRACE_COLUMNS
    assert len(trace) == 1501
    for cycle, row in enumerate(trace):
        assert int(row['cycle_id']) == cycle and float(row['t']) == pytest.approx(.01 * cycle)
        if row['state_valid'] == 'false':
            assert all(row[name] == '' for name in ('vy_mps', 'yaw_rate_radps', 'beta_rad', 'yaw_bias_radps'))
            assert row['fallback_active'] == 'true'
        else:
            assert all(row[name] != '' for name in ('vy_mps', 'yaw_rate_radps', 'beta_rad', 'yaw_bias_radps'))


def test_healthy_gate_closure_keeps_adapted_output(demo):
    trace = rows(demo / 'integrated.csv')
    held = [row for row in trace if row['parameter_source'] == 'adapted_held']
    assert held
    for row in held:
        assert row['fallback_active'] == 'false' and row['state_valid'] == 'true'
        assert row['m6_updated'] == 'false'
        assert row['selected_cf_over_m'] == row['rls_cf_over_m']
        assert row['selected_cr_over_m'] == row['rls_cr_over_m']
        previous = trace[int(row['cycle_id']) - 1]
        assert row['m6_update_count'] == previous['m6_update_count']
        assert row['rls_cf_over_m'] == previous['rls_cf_over_m']
        assert row['rls_cr_over_m'] == previous['rls_cr_over_m']
    assert any(row['m5_open'] == 'false' for row in held)


@pytest.mark.parametrize('name,filename,health', [
    ('forced_failure', 'forced-failure.csv', 'numerical_failure'),
    ('missing_steering', 'missing-steering.csv', 'unsupported'),
])
def test_faults_drop_validity_select_nominal_and_preserve_rls(demo, name, filename, health):
    run = read_json(demo / 'summary.json')['runs'][name]
    event = run['event']
    assert event['cycle'] == FAULT_CYCLE and event['prior_update_count'] == 532
    assert event['current_m3_health'] == health and event['rls_state_unchanged']
    assert event['previous_selected_ratios'] != run['nominal_ratios']
    assert event['selection']['ratios'] == run['nominal_ratios']
    assert event['selection']['fallback_active'] and not event['selection']['state_valid']
    trace = rows(demo / filename)
    before, fault = trace[FAULT_CYCLE - 1:FAULT_CYCLE + 1]
    assert fault['m3_health'] == health
    assert fault['parameter_source'] == 'nominal_fallback'
    assert fault['vy_mps'] == fault['yaw_bias_radps'] == ''
    assert fault['m6_update_count'] == before['m6_update_count']
    assert fault['rls_cf_over_m'] == before['rls_cf_over_m']
    assert fault['rls_cr_over_m'] == before['rls_cr_over_m']


def test_real_numeric_failure_is_latched_by_existing_m3(demo):
    trace = rows(demo / 'forced-failure.csv')
    assert all(row['m3_health'] == 'numerical_failure' and row['state_valid'] == 'false'
               and row['m6_updated'] == 'false' for row in trace[FAULT_CYCLE:])
    control = rows(demo / 'integrated.csv')
    assert trace[:FAULT_CYCLE] == control[:FAULT_CYCLE]


def test_m9_stays_synthetic_and_missing_torque_unknown(demo):
    capture = read_json(demo / 'm9-synthetic.json')
    assert capture['scope'] == 'SYNTHETIC_DECLARED_TORQUE_ONLY_NOT_M9_B'
    assert capture['thresholds_experimental']
    cases = {entry['case']: entry for entry in capture['cases']}
    assert cases['AC09']['result']['driver_torque_nm'] == pytest.approx(.6)
    assert cases['AC09']['hands_on'] is True
    assert cases['hands_off']['hands_on'] is False
    assert cases['right_torque']['result']['driver_torque_nm'] == pytest.approx(-.6)
    for name in ('missing_aligning', 'stale_eps', 'raw_motor_unmapped'):
        assert cases[name]['result']['valid'] is False and cases[name]['hands_on'] is None
        assert cases[name]['result']['driver_torque_nm'] is None
    assert all(entry['result']['override'] is None for entry in capture['cases'])


def test_actual_member_a_replay_has_no_fabricated_correction(demo):
    run = read_json(demo / 'summary.json')['runs']['member_a_replay']
    assert run['counts']['cycles'] == 801
    assert run['counts']['m6_updates'] == 0 and run['counts']['gate_open'] == 0
    assert run['final_adaptive_ratios'] == run['nominal_ratios']
    assert all(row['ay_status'] == 'raw' for row in rows(demo / 'member-a-replay.csv'))


def test_fresh_demo_is_byte_reproducible(demo, tmp_path):
    second = tmp_path / 'repeat'
    main(['demo', '--output', str(second)])
    assert fingerprint(second) == fingerprint(demo)


def test_replay_cli_does_not_read_scoring_or_true_vehicle(demo, tmp_path, monkeypatch):
    inputs = tmp_path / 'inputs'
    shutil.copytree(demo / 'member-a-inputs', inputs)
    for name in ('straight-gt.csv', 'straight-sim-truth.csv', 'vehicle-reference.csv'):
        (inputs / name).write_text('POISONED SCORING FILE')
    original_open = Path.open

    def guard(path, *args, **kwargs):
        if any(token in path.name for token in ('-gt', 'truth', 'reference', 'vehicle-true')):
            raise AssertionError(f'Runtime read of scoring file: {path}')
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', guard)
    output = tmp_path / 'replay'
    main(replay_args(inputs, output))
    result = read_json(output / 'summary.json')
    assert result['status'] == 'completed'
    assert result['run'] == read_json(demo / 'summary.json')['runs']['member_a_replay']
    assert (output / 'replay.csv').read_bytes() == (demo / 'member-a-replay.csv').read_bytes()


@pytest.mark.parametrize('fault', ['missing_file', 'partial_nominal', 'settings_mismatch',
                                 'bad_grid', 'bad_hold', 'manifest_list', 'bad_json'])
def test_cli_input_errors_exit_nonzero_without_success(demo, tmp_path, fault, capsys):
    inputs = tmp_path / 'inputs'
    shutil.copytree(demo / 'member-a-inputs', inputs)
    if fault == 'missing_file':
        (inputs / 'nominal-set.csv').rename(inputs / 'unused.csv')
    elif fault == 'partial_nominal':
        (inputs / 'nominal-set.csv').write_text('parameter,value\nK_us,0.005\n')
    elif fault == 'settings_mismatch':
        path = inputs / 'settings.json'
        settings = read_json(path)
        settings['nominal']['mass_kg'] += 1
        path.write_text(json.dumps(settings))
    elif fault in ('bad_grid', 'bad_hold'):
        path = inputs / 'straight-ego.csv'
        data = rows(path)
        if fault == 'bad_grid':
            data[1]['t'] = '.02'
        else:
            data[1]['Vehicle speed'] = str(float(data[1]['Vehicle speed']) + 1.)
        with path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(data[0]))
            writer.writeheader()
            writer.writerows(data)
    elif fault == 'manifest_list':
        (inputs / 'manifest.json').write_text('[]')
    elif fault == 'bad_json':
        (inputs / 'manifest.json').write_text('{broken')
    output = tmp_path / 'failed'
    with pytest.raises(SystemExit) as error:
        main(replay_args(inputs, output))
    assert error.value.code == 2
    assert read_json(output / 'error.json')['status'] == 'failed'
    assert not (output / 'summary.json').exists()
    assert 'Baseline failed' in capsys.readouterr().err


def test_existing_output_is_never_overwritten(demo):
    original = fingerprint(demo)
    with pytest.raises(SystemExit) as error:
        main(['demo', '--output', str(demo)])
    assert error.value.code == 2 and fingerprint(demo) == original
