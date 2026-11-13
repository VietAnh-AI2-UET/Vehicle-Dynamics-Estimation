"""Offline metrics cannot hide missing evidence or reuse runtime inputs."""

from copy import deepcopy

import pytest

from benchmarks.driver_torque_scoring import score_driver


def case(delay=0.):
    outputs, references = [], []
    for cycle in range(301):
        t = cycle / 100
        on = 1. <= t < 2.
        estimated = 1. + delay <= t < 2.
        outputs.append(dict(schema='VDE_MEMBER_B_OUTPUT_V1', t=t, clock_id='clock',
                            frame_id=dict(session_id='run'),
                            driver=dict(valid=True, hands_on=estimated, torque_nm=.6 if on else 0.)))
        references.append(dict(t=t, T_driver_ref=.6 if on else 0., hands_on_ref=on))
    manifest = dict(schema='VDE_DRIVER_REFERENCE_V1', role='scoring_only',
                    source_kind='independent_plant_driver', clock_id='clock', session_id='run',
                    events=[dict(t=0., state=False), dict(t=1., state=True), dict(t=2., state=False)])
    return outputs, references, manifest


@pytest.mark.parametrize('delay,expected', [(0., 'pass'), (.2, 'pass'), (.21, 'fail')])
def test_delay_boundaries(delay, expected):
    result = score_driver(*case(delay))
    assert result['acceptance'] == expected
    assert result['delay_s'] == pytest.approx([delay])
    assert result['torque_rmse_nm'] == 0.


@pytest.mark.parametrize('frames,expected', [(1, 'pass'), (2, 'fail'), (3, 'fail')])
def test_false_on_is_time_weighted_strictly_below_one_percent(frames, expected):
    outputs, refs, manifest = case()
    for row in outputs[:frames]:
        row['driver']['hands_on'] = True
    result = score_driver(outputs, refs, manifest)
    assert result['false_on_rate'] == pytest.approx(frames * .01 / 2.)
    assert result['acceptance'] == expected


def test_unknown_is_not_hands_off_or_a_passing_coverage_result():
    outputs, refs, manifest = case()
    outputs[10]['driver'].update(valid=False, hands_on=None, torque_nm=None)
    result = score_driver(outputs, refs, manifest)
    assert result['unknown_frames'] == 1
    assert result['unknown_duration_s'] == pytest.approx(.01)
    assert result['classified_coverage'] == pytest.approx(1 - .01 / 3)
    assert result['false_on_rate'] == 0.
    assert result['acceptance'] == 'fail'


def test_missed_and_preexisting_on_do_not_count_as_immediate_detection():
    outputs, refs, manifest = case()
    for row in outputs:
        row['driver']['hands_on'] = True
    result = score_driver(outputs, refs, manifest)
    assert result['preexisting_on_events'] == result['missed_events'] == 1
    assert result['delay_s'] == [None] and result['acceptance'] == 'fail'


def test_partial_final_event_is_censored():
    outputs, refs, manifest = case()
    outputs, refs = outputs[:106], refs[:106]
    manifest['events'] = manifest['events'][:2]
    for row in outputs:
        row['driver']['hands_on'] = False
    result = score_driver(outputs, refs, manifest)
    assert result['censored_events'] == 1 and result['acceptance'] == 'not_evaluable'


def test_arithmetic_and_missing_references_can_never_close_acceptance():
    outputs, refs, manifest = case()
    manifest['source_kind'] = 'arithmetic_fixture'
    assert score_driver(outputs, refs, manifest)['acceptance'] == 'not_evaluable'
    assert score_driver(outputs, None, None)['acceptance'] == 'not_evaluable'


@pytest.mark.parametrize('mutation', ['identity', 'gap', 'time', 'event', 'reference', 'provenance'])
def test_reference_contract_fails_closed(mutation):
    outputs, refs, manifest = deepcopy(case())
    if mutation == 'identity':
        outputs[0]['clock_id'] = 'other'
    elif mutation == 'gap':
        del outputs[20]
        del refs[20]
    elif mutation == 'time':
        refs[20]['t'] += .001
    elif mutation == 'event':
        manifest['events'][1]['state'] = False
    elif mutation == 'reference':
        refs[100]['hands_on_ref'] = False
    else:
        manifest['source_kind'] = 'estimator_threshold'
    with pytest.raises(ValueError):
        score_driver(outputs, refs, manifest)
