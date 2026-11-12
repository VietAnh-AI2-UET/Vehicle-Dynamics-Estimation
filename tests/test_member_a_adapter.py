"""MB-1 compatibility against actual Member A writers and simulator exports."""

import csv
from dataclasses import replace
from math import pi
from pathlib import Path

import pytest

from benchmarks.member_a_adapter import CHANNELS, read_ego, read_nominal, simulator_manifest
from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m5_replay_adapter import M5ReplayRunner
from benchmarks.m6_demo import rls_settings
from script.estimators.nominal.run import NominalSet
from script.estimators.nominal.writers import write_nominal_set
from script.sim.config import load_inputs
from script.sim.run import simulate
from script.sim.sensors import make_ego
from script.sim.writers import write_all
from vde.excitation_gate import InputStatus
from vde.parameter_rls import CorneringRLS, RLSReason


@pytest.fixture
def export(tmp_path):
    # Real Member A plant/sensor/writer implementation, shortened for contract
    # tests. Nominal values below are a DECLARED OVERRIDE, not fit/truth input.
    config, vehicle, points = load_inputs(Path('script/sim/configs/circle.yaml'))
    config = replace(config, duration_s=.12)
    states, conditions = simulate(config, vehicle, points)
    write_all(tmp_path, config, vehicle, states, conditions, make_ego(states, conditions, config, vehicle))
    write_nominal_set(NominalSet(Cf0=80000., Cr0=100000., Iz=2500.), tmp_path / 'nominal-set.csv')
    return tmp_path


@pytest.fixture
def manifest():
    return simulator_manifest(session_id='mb1-circle-fixture', coordinate_contract='cog-v1',
                              vehicle_id='mb1-vehicle', nominal_set_id='explicit-override-v1')


def nominal(export, manifest):
    return read_nominal(export / 'vehicle-measured.csv', export / 'nominal-set.csv', manifest)


def read_rows(path):
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        return reader.fieldnames, list(reader)


def write_rows(path, header, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=header)
        writer.writeheader()
        writer.writerows(rows)


def test_actual_nominal_writer_and_measured_split(export, manifest):
    imported = nominal(export, manifest)
    p = imported.parameters
    assert (p.mass_kg, p.lf_m, p.lr_m, p.steering_ratio) == (1600., 1.2, 1.6, 15.)
    assert (p.cf_n_per_rad, p.cr_n_per_rad, p.inertia_kgm2) == (80000., 100000., 2500.)
    assert (imported.vehicle_id, imported.nominal_set_id) == ('mb1-vehicle', 'explicit-override-v1')


def test_actual_raw_export_units_original_time_and_identity(export, manifest):
    samples = list(read_ego(export / 'circle-ego.csv', manifest, nominal(export, manifest)))
    _, rows = read_rows(export / 'circle-ego.csv')
    assert len(samples) == 13
    for cycle, (sample, row) in enumerate(zip(samples, rows)):
        raw = sample.raw
        assert raw.frame_id.session_id == manifest['session_id']
        assert raw.frame_id.cycle_id == cycle and raw.frame_id.sensor_epoch == 0
        assert raw.coordinate_contract == 'cog-v1' and sample.m3_epoch == 0
        assert raw.t == pytest.approx(cycle * .01)
        assert raw.ego.v.value == pytest.approx(float(row['Vehicle speed']) / 3.6)
        assert raw.ego.v.source_t == pytest.approx((cycle // 2) * .02)
        assert raw.ego.r.value == pytest.approx(float(row['Yaw rate, raw']) * pi / 180)
        assert raw.ego.r.source_t == raw.t
        assert sample.steering_wheel_angle.value == pytest.approx(float(row['Steering wheel angle']) * pi / 180)
        assert raw.ax.value == float(row['Longitudinal acceleration, raw'])
        assert raw.ay.value == float(row['Lateral acceleration, raw'])
        assert raw.ego.standstill.value is False
        assert len(raw.ego.wheels) == 4
    assert samples[1].raw.ego.v == samples[0].raw.ego.v


def test_actual_frames_feed_unchanged_m2_m3_m5_m6(export, manifest):
    imported = nominal(export, manifest)
    settings = replace(synthetic_settings('moving_startup'), nominal=imported.parameters)
    # Coordinate identity is an explicit caller choice, never a filename guess.
    manifest = dict(manifest, coordinate_contract=settings.ekf.coordinate_contract)
    runner = M5ReplayRunner(settings, *experimental_settings())
    rls = CorneringRLS(imported.parameters, rls_settings())
    initial = rls.result()
    estimates = 0
    for sample in read_ego(export / 'circle-ego.csv', manifest, imported):
        outcome = runner.step(sample)
        mapped = outcome.m5
        estimates += outcome.pipeline.estimate is not None
        assert mapped.frame.delta_road.signal.value == sample.steering_wheel_angle.value / 15.
        assert mapped.frame.ay_corr.status is InputStatus.RAW
        assert 'fr_c4_ay_correction_unavailable' in mapped.prerequisites
        assert not mapped.decision.gate_open
        result = rls.update(mapped, None)
        assert result.reason is RLSReason.GATE_CLOSED
        assert (result.theta, result.covariance) == (initial.theta, initial.covariance)
    assert estimates == 13
    assert rls.result().update_count == 0


@pytest.mark.parametrize('field,value', [
    ('units', {}), ('rates_hz', {}), ('nominal_units', {}), ('producer_revision', 'new-unreviewed'),
    ('axes', 'Y_RIGHT'), ('speed_semantics', 'SPEED_MAGNITUDE'),
    ('steering_semantics', 'ROAD_WHEEL'), ('timing', 'LINEAR_INTERPOLATED'),
    ('validity', 'ASSUMED_HEALTHY'), ('period_s', .02), ('t_first', 1.),
    ('nominal_role', 'SIMULATOR_TRUTH'), ('session_id', ''), ('vehicle_id', ''),
    ('nominal_set_id', ''), ('sensor_epoch', -1), ('m3_epoch', True),
])
def test_undeclared_or_incompatible_contract_blocks_import(export, manifest, field, value):
    with pytest.raises(ValueError):
        nominal(export, dict(manifest, **{field: value}))


@pytest.mark.parametrize('field', ['vehicle_id', 'nominal_set_id'])
def test_nominal_identity_mismatch(export, manifest, field):
    imported = nominal(export, manifest)
    with pytest.raises(ValueError, match='identity mismatch'):
        list(read_ego(export / 'circle-ego.csv', dict(manifest, **{field: 'other'}), imported))


def test_explicit_session_epochs_are_preserved(export, manifest):
    manifest = dict(manifest, session_id='new-run', sensor_epoch=2, m3_epoch=3)
    sample = next(read_ego(export / 'circle-ego.csv', manifest, nominal(export, manifest)))
    assert sample.raw.frame_id.session_id == 'new-run'
    assert sample.raw.frame_id.sensor_epoch == 2 and sample.m3_epoch == 3
    assert sample.raw.frame_id.cycle_id == 0


@pytest.mark.parametrize('value', ['NaN', '', 'inf', '-inf'])
def test_nonfinite_sensor_values_stay_invalid(export, manifest, value):
    path = export / 'circle-ego.csv'
    header, rows = read_rows(path)
    rows[0]['Yaw rate, raw'] = value
    rows[0]['Vehicle speed'] = rows[1]['Vehicle speed'] = value
    write_rows(path, header, rows)
    samples = list(read_ego(path, manifest, nominal(export, manifest)))
    for signal in (samples[0].raw.ego.r, samples[0].raw.ego.v, samples[1].raw.ego.v):
        assert signal.value is None and not signal.valid and signal.source_t == 0.


@pytest.mark.parametrize('change,error', [
    ('time_gap', 'grid discontinuity'), ('duplicate_time', 'grid discontinuity'),
    ('held_change', 'held value changed'), ('bad_flag', '0/1'), ('text', 'nonnumeric'),
    ('reference_column', 'schema'), ('missing_column', 'schema'), ('duplicate_column', 'schema'),
])
def test_bad_export_is_rejected(export, manifest, change, error):
    path = export / 'circle-ego.csv'
    header, rows = read_rows(path)
    if change == 'time_gap':
        rows[1]['t'] = '.03'
    elif change == 'duplicate_time':
        rows[1]['t'] = '0'
    elif change == 'held_change':
        rows[1]['Vehicle speed'] = str(float(rows[1]['Vehicle speed']) + 1)
    elif change == 'bad_flag':
        rows[0]['Standstill'] = '2'
    elif change == 'text':
        rows[0]['Yaw rate, raw'] = 'invalid-text'
    elif change == 'reference_column':
        header.append('vy_ref')
        for row in rows:
            row['vy_ref'] = '1'
    elif change == 'missing_column':
        header.remove('Yaw rate, raw')
        for row in rows:
            del row['Yaw rate, raw']
    elif change == 'duplicate_column':
        header.append('Vehicle speed')
    write_rows(path, header, rows)
    with pytest.raises(ValueError, match=error):
        list(read_ego(path, manifest, nominal(export, manifest)))


@pytest.mark.parametrize('name', ['m', 'lf', 'lr', 'steering_ratio'])
def test_missing_measured_parameter_named(export, manifest, name):
    path = export / 'vehicle-measured.csv'
    header, rows = read_rows(path)
    write_rows(path, header, [row for row in rows if row['parameter'] != name])
    with pytest.raises(ValueError, match=name):
        nominal(export, manifest)


@pytest.mark.parametrize('name', ['Cf0', 'Cr0', 'Iz'])
def test_partial_nominal_set_does_not_read_reference_or_guess(export, manifest, name):
    path = export / 'nominal-set.csv'
    header, rows = read_rows(path)
    write_rows(path, header, [row for row in rows if row['parameter'] != name])
    with pytest.raises(ValueError, match=name):
        nominal(export, manifest)


def test_actual_circle_only_output_is_incomplete_for_online(export, manifest):
    write_nominal_set(NominalSet(K_us=.005), export / 'nominal-set.csv')
    with pytest.raises(ValueError, match='Cf0'):
        nominal(export, manifest)


@pytest.mark.parametrize('value', ['NaN', 'inf', '-1', '0', 'not-a-number'])
def test_bad_nominal_parameter(export, manifest, value):
    path = export / 'nominal-set.csv'
    header, rows = read_rows(path)
    rows[0]['value'] = value
    write_rows(path, header, rows)
    with pytest.raises(ValueError):
        nominal(export, manifest)


def test_duplicate_nominal_parameter(export, manifest):
    path = export / 'nominal-set.csv'
    header, rows = read_rows(path)
    write_rows(path, header, rows + [rows[0]])
    with pytest.raises(ValueError, match='duplicate'):
        nominal(export, manifest)


def test_measured_inertia_used_and_conflicts_rejected(export, manifest):
    path = export / 'vehicle-measured.csv'
    header, rows = read_rows(path)
    rows.append(dict(parameter='Iz', value='2600', source='fixture-bench'))
    write_rows(path, header, rows)
    with pytest.raises(ValueError, match='Iz mismatch'):
        nominal(export, manifest)
    nominal_header, nominal_rows = read_rows(export / 'nominal-set.csv')
    write_rows(export / 'nominal-set.csv', nominal_header,
               [row for row in nominal_rows if row['parameter'] != 'Iz'])
    assert nominal(export, manifest).parameters.inertia_kgm2 == 2600.


def test_no_scoring_file_or_true_vehicle_is_read(export, manifest, monkeypatch):
    before = list(read_ego(export / 'circle-ego.csv', manifest, nominal(export, manifest)))
    # The actual generator wrote these files; poisoning them cannot affect
    # runtime conversion or nominal import. Reject access as well as parsing.
    for name in ('circle-gt.csv', 'circle-sim-truth.csv', 'vehicle-reference.csv'):
        (export / name).write_text('POISON: not a runtime input')
    original_open = Path.open

    def guarded(path, *args, **kwargs):
        if any(token in path.name for token in ('-gt', 'truth', 'reference', 'vehicle-true')):
            raise AssertionError(f'reference read attempted: {path}')
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', guarded)
    assert list(read_ego(export / 'circle-ego.csv', manifest, nominal(export, manifest))) == before


def test_catalogue_contract_matches_actual_producer():
    from script.log_loader.signals import BY_CSV_NAME
    from script.sim.sensors import RATE_HZ
    from script.sim.writers import EGO_COLUMNS

    emitter = {name: (key, scale) for key, (name, scale) in EGO_COLUMNS.items()}
    for raw, m12, _, unit, scale, every in CHANNELS:
        key, writer_scale = emitter[raw]
        assert BY_CSV_NAME[raw].name == m12 and BY_CSV_NAME[raw].unit == unit
        assert RATE_HZ.get(key, 100) == 100 // every
        assert scale * writer_scale == pytest.approx(1.)
