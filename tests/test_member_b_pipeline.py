"""Runnable integration CLI: deterministic replay and unavailable channels."""

import json
from pathlib import Path

import pytest

from benchmarks.member_b_baseline import main as baseline_main
from benchmarks.member_b_pipeline import main


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


@pytest.fixture(scope='module')
def demo(tmp_path_factory):
    output = tmp_path_factory.mktemp('composed') / 'demo'
    main(['demo', '--output', str(output)])
    return output


def test_demo_preserves_baseline_and_labels_m9_fixture(demo):
    result = read(demo / 'summary.json')
    assert result['status'] == 'completed'
    assert result['runs']['complete']['counts']['m6_updates'] == 538
    assert result['runs']['complete']['counts']['driver_valid'] == 1501
    assert result['runs']['missing_optional']['counts']['m6_updates'] == 0
    assert result['runs']['missing_optional']['counts']['hands_on_unknown'] == 1501
    assert read(demo / 'fixture-score.json')['acceptance'] == 'not_evaluable'


def test_normalized_packet_replay_is_byte_identical_and_reference_isolation(demo, tmp_path, monkeypatch):
    output = tmp_path / 'replay'
    original = Path.open

    def guard(path, *args, **kwargs):
        assert 'reference' not in path.name
        return original(path, *args, **kwargs)

    monkeypatch.setattr(Path, 'open', guard)
    main(['replay', '--input', str(demo / 'frames.jsonl'), '--config', str(demo / 'config.json'),
          '--output', str(output)])
    assert (output / 'outputs.jsonl').read_bytes() == (demo / 'outputs.jsonl').read_bytes()


def test_offline_score_is_separate_and_cannot_qualify_arithmetic_fixture(demo, tmp_path):
    output = tmp_path / 'score'
    main(['score', '--outputs', str(demo / 'outputs.jsonl'), '--references', str(demo / 'fixture-references.jsonl'),
          '--manifest', str(demo / 'fixture-reference-manifest.json'), '--output', str(output)])
    assert read(output / 'summary.json') == read(demo / 'fixture-score.json')


@pytest.mark.parametrize('text', ['', '{"bad": true}\n', '{"t": NaN}\n'])
def test_bad_packets_have_error_and_no_success_summary(demo, tmp_path, text):
    source = tmp_path / 'bad.jsonl'
    source.write_text(text, encoding='utf-8')
    output = tmp_path / 'failed'
    with pytest.raises(SystemExit) as error:
        main(['replay', '--input', str(source), '--config', str(demo / 'config.json'), '--output', str(output)])
    assert error.value.code == 2 and read(output / 'error.json')['status'] == 'failed'
    assert not (output / 'summary.json').exists()


def test_output_directory_is_not_overwritten(demo):
    before = (demo / 'summary.json').read_bytes()
    with pytest.raises(SystemExit):
        main(['demo', '--output', str(demo)])
    assert (demo / 'summary.json').read_bytes() == before


def test_latest_member_a_raw_export_runs_without_torque_or_fr_c4(tmp_path):
    baseline = tmp_path / 'old-demo'
    baseline_main(['demo', '--output', str(baseline)])
    inputs = baseline / 'member-a-inputs'
    output = tmp_path / 'member-a'
    main(['member-a', '--ego', str(inputs / 'straight-ego.csv'),
          '--measured', str(inputs / 'vehicle-measured.csv'), '--nominal', str(inputs / 'nominal-set.csv'),
          '--manifest', str(inputs / 'manifest.json'), '--settings', str(inputs / 'settings.json'),
          '--output', str(output)])
    counts = read(output / 'summary.json')['run']['counts']
    assert counts['frames'] == counts['hands_on_unknown'] == 801
    assert counts['state_valid'] > 0 and counts['m6_updates'] == counts['driver_valid'] == 0
