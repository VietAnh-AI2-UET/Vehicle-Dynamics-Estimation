"""Current output selection, independently of update/freeze in RLS memory."""

from dataclasses import replace
import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from benchmarks.m5_m10_replay import experimental_settings
from benchmarks.m5_replay_adapter import M5ReplayRunner
from benchmarks.m6_demo import rls_settings
from benchmarks.m6_integrated_simulation import (
    CorrectedYawDerivative, aligned_observation, calibrated_ay, simulated_stream,
)
from vde.parameter_rls import CorneringRLS, RLSReason as R
from vde.parameter_selection import ParameterSource as S, select_parameters
from vde.state_estimator import EKFHealth


@pytest.fixture(scope='module')
def accepted():
    settings = synthetic_settings('straight')
    runner = M5ReplayRunner(settings, *experimental_settings(), allow_test_ay_correction=True)
    estimator = CorneringRLS(settings.nominal, rls_settings())
    derivative = CorrectedYawDerivative()
    for _, sample, _unused_scoring in simulated_stream():
        outcome = runner.step(sample, corrected_ay=calibrated_ay(sample))
        target = derivative.update(outcome.m5.frame, outcome.m5.yaw_mode)
        observation, _ = aligned_observation(outcome.m5, target)
        result = estimator.update(outcome.m5, observation)
        if result.updated:
            return settings.nominal, outcome.m5.frame, outcome.pipeline.estimate, result
    pytest.fail('fixture requires an actual accepted M6 update')


def select(accepted, *, estimate='original', result='original', gate=True, frame=None):
    nominal, original_frame, original_estimate, original_result = accepted
    return select_parameters(nominal, frame or original_frame,
                             original_estimate if estimate == 'original' else estimate,
                             original_result if result == 'original' else result, gate_open=gate)


def test_accepted_update_is_selected_and_kus_uses_ratios(accepted):
    nominal, _, _, result = accepted
    selected = select(accepted)
    assert selected.source is S.ADAPTED_UPDATED and selected.state_valid and not selected.fallback_active
    assert selected.ratios == result.theta
    assert selected.kus_rad_per_mps2 == pytest.approx(
        (nominal.lr_m / result.theta[0] - nominal.lf_m / result.theta[1]) / (nominal.lf_m + nominal.lr_m))


def test_closed_gate_holds_adapted_not_nominal(accepted):
    result = replace(accepted[3], updated=False, reason=R.GATE_CLOSED)
    before = (result.theta, result.covariance)
    selected = select(accepted, result=result, gate=False)
    assert selected.source is S.ADAPTED_HELD and not selected.fallback_active
    assert selected.state_valid and selected.ratios == result.theta
    nominal = accepted[0]
    assert selected.ratios != (nominal.cf_n_per_rad / nominal.mass_kg, nominal.cr_n_per_rad / nominal.mass_kg)
    assert (result.theta, result.covariance) == before


def test_qualified_predict_only_retains_accepted_parameters(accepted):
    estimate = replace(accepted[2], health=EKFHealth.PREDICT_ONLY, yaw_update_used=False)
    result = replace(accepted[3], updated=False, reason=R.GATE_CLOSED)
    selected = select(accepted, estimate=estimate, result=result, gate=False)
    assert selected.source is S.ADAPTED_HELD and selected.state_valid


def test_no_updates_yet_is_nominal_initial_not_estimator_failure(accepted):
    result = replace(accepted[3], updated=False, reason=R.GATE_CLOSED, update_count=0)
    selected = select(accepted, result=result, gate=False)
    assert selected.source is S.NOMINAL_INITIAL and selected.state_valid
    assert not selected.fallback_active


@pytest.mark.parametrize('health', [EKFHealth.INITIALIZING, EKFHealth.LOW_SPEED,
                                  EKFHealth.UNSUPPORTED, EKFHealth.NUMERICAL_FAILURE])
def test_unreliable_m3_selects_nominal_and_drops_validity(accepted, health):
    nominal = accepted[0]
    estimate = replace(accepted[2], health=health, lateral_valid=False, yaw_bias_valid=False)
    selected = select(accepted, estimate=estimate)
    assert selected.source is S.NOMINAL_FALLBACK and selected.fallback_active
    assert not selected.state_valid
    assert selected.ratios == (nominal.cf_n_per_rad / nominal.mass_kg, nominal.cr_n_per_rad / nominal.mass_kg)


def test_unavailable_m3_is_not_a_valid_zero_estimate(accepted):
    selected = select(accepted, estimate=None)
    assert selected.reason == 'm3_unavailable' and not selected.state_valid and selected.fallback_active


@pytest.mark.parametrize('field', ['lateral_valid', 'yaw_bias_valid'])
def test_each_validity_flag_is_required(accepted, field):
    assert select(accepted, estimate=replace(accepted[2], **{field: False})).fallback_active


@pytest.mark.parametrize('field,value', [('t', 999.), ('m3_epoch', 7), ('frame_id', None)])
def test_old_or_mismatched_estimate_is_rejected(accepted, field, value):
    estimate = accepted[2]
    if field == 'm3_epoch':
        estimate = replace(estimate, feedback=replace(estimate.feedback, m3_epoch=value))
    else:
        estimate = replace(estimate, **{field: value})
    assert select(accepted, estimate=estimate).reason == 'm3_frame_mismatch'


@pytest.mark.parametrize('field,value', [('vy_mps', None), ('yaw_rate_radps', float('nan')),
                                      ('total_yaw_bias_radps', float('inf')), ('sideslip_rad', None),
                                      ('information_t', 999.)])
def test_invalid_numbers_cannot_be_relabelled_valid(accepted, field, value):
    assert select(accepted, estimate=replace(accepted[2], **{field: value})).reason == 'invalid_m3_state'


@pytest.mark.parametrize('reason', [R.NUMERIC, R.BOUNDS, R.IDENTITY, R.REPLAY])
def test_parameter_failures_select_nominal(accepted, reason):
    result = replace(accepted[3], updated=False, reason=reason)
    selected = select(accepted, result=result)
    assert selected.fallback_active and selected.reason == 'm6_' + reason.value


@pytest.mark.parametrize('reason', [R.NO_NEW_OBSERVATION, R.OBSERVATION, R.SOURCE])
def test_skips_do_not_overwrite_healthy_accepted_parameters(accepted, reason):
    selected = select(accepted, result=replace(accepted[3], updated=False, reason=reason))
    assert selected.source is S.ADAPTED_HELD and selected.ratios == accepted[3].theta


@pytest.mark.parametrize('changes', [
    {'theta': (float('nan'), 50.)}, {'theta': (0., 50.)}, {'theta': None},
    {'covariance': ((1., 2.), (2., 1.))}, {'covariance': ((1., 1.), (0., 1.))},
    {'covariance': ((float('inf'), 0.), (0., 1.))}, {'covariance': None},
    {'update_count': -1}, {'update_count': True}, {'update_count': 0},
    {'updated': False}, {'reason': 'unknown'},
])
def test_invalid_parameter_state_is_never_published(accepted, changes):
    assert select(accepted, result=replace(accepted[3], **changes)).reason == 'invalid_parameter_state'


def test_update_without_gate_permission_selects_nominal(accepted):
    assert select(accepted, gate=False).reason == 'update_without_current_permission'


def test_selector_does_not_latch_or_change_rls_memory(accepted):
    first = select(accepted)
    select(accepted, estimate=replace(accepted[2], lateral_valid=False))
    assert select(accepted) == first


@pytest.mark.parametrize('change', [{'m3_epoch': -1}, {'t': float('nan')}, {'frame_id': None}])
def test_invalid_current_frame_requires_explicit_error(accepted, change):
    with pytest.raises(ValueError):
        select(accepted, frame=replace(accepted[1], **change))


def test_gate_permission_must_be_boolean(accepted):
    with pytest.raises(ValueError):
        select(accepted, gate=1)
