"""Actual bias consumption, shared posterior, conservative covariance and validity."""
from dataclasses import replace
from math import radians

import numpy as np
import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from vde.ay_bias_pilot import AyBiasPilot
from vde.bias_feedback import FrameId, M2InputFrame
from vde.bias_removal import GateSample, Signal
from vde.integrated_state_b import IntegratedSession, ay_correction_bound
from vde.parameter_rls import CorneringRLS


def record(k, rate=100):
    t = round(k * .01, 8)
    imu_t = t if rate == 100 else round((k // 2) * .02, 8)
    wheel_t = round((k // 2) * .02, 8)
    v = Signal(15., True, wheel_t)
    gate = GateSample(t, Signal(False, True, wheel_t), v,
        Signal(radians(.3), True, imu_t), (v, v, v, v))
    raw = M2InputFrame(FrameId('integrated-test', 0, k), t, 'test-specific-force-v1', gate,
        Signal(.02, True, imu_t), Signal(.05 + (.3 if imu_t >= 8. else 0.), True, imu_t))
    from vde.state_pipeline import EgoSample
    return EgoSample(raw, Signal(0., True, t), 0), Signal(0., True, wheel_t)


def session():
    return IntegratedSession(synthetic_settings('straight'), record(0)[0], clock_id='test-clock', end_t=25.)


def test_online_bias_really_changes_corrected_AY_and_state_uses_same_posterior(monkeypatch):
    def forbidden(*a, **kw):
        raise AssertionError('M6 must stay unconstructed')
    monkeypatch.setattr(CorneringRLS, '__init__', forbidden)
    runtime = session()
    standalone = AyBiasPilot(runtime.backend.settings, runtime.backend.evidence)
    observed = []
    for k in range(1801):
        sample, slope = record(k)
        out = runtime.step(sample, slope)
        original = standalone.step(sample, road_slope=slope, clock_id='test-clock', parameters=runtime.parameters)
        assert replace(out.bias_producer, accepted_biases=original.accepted_biases) == original
        assert out.native.state == original.state and out.native.covariance == original.covariance
        assert out.yaw_bias.value == original.accepted_biases.yaw_bias.value
        assert out.ax_bias.value == original.accepted_biases.ax_bias.value
        assert out.m6_locked and not out.learning_allowed and out.parameter_version == 0
        if out.ay_bias.available:
            assert out.ay_bias.value == out.native.state[3]
            assert out.vy.value == out.native.state[0] and out.yaw.value == out.native.state[1]
            assert out.ay_corr.value == pytest.approx(sample.raw.ay.value - out.gravity.value - out.ay_bias.value)
            observed.append(out)
    before = [o.ay_bias.value for o in observed if 6. <= o.t < 8.]
    after = [o.ay_bias.value for o in observed if o.t >= 16.]
    assert abs(np.mean(before) - .05) < .05 and abs(np.mean(after) - .35) < .05
    assert abs(np.mean([o.ay_corr.value for o in observed if o.t >= 16.])) < .07
    assert out.gyro_corr.value == pytest.approx(sample.raw.ego.r.value - out.yaw_bias.value)
    assert out.ax_corr.value == pytest.approx(sample.raw.ax.value - out.ax_bias.value)
    assert dict(out.bias_consumption)['b_ay'] == 'joint_M3_posterior_and_ay_corr'


@pytest.mark.parametrize('rate', (50, 100))
def test_integrated_session_publishes_ax_bias_during_standstill_before_speed_filter_warmup(rate):
    runtime = session()
    original = AyBiasPilot(runtime.backend.settings, runtime.backend.evidence)
    for k in range(101):
        sample, slope = record(k, rate)
        raw = sample.raw
        zero = replace(raw.ego.v, value=0.)
        ego = replace(raw.ego, v=zero, wheels=(zero,) * 4,
                      standstill=replace(raw.ego.standstill, value=True))
        sample = replace(sample, raw=replace(raw, ego=ego))
        baseline = original.step(sample, road_slope=slope, clock_id='test-clock', parameters=runtime.parameters)
        result = runtime.step(sample, slope)

    assert not baseline.accepted_biases.ax_bias.available
    assert result.ax_bias.reason == 'AX_stationary_distinct_grade_compensated_pairs'
    assert result.ax_bias.value == pytest.approx(.02)
    assert result.ax_corr.value == pytest.approx(0.)
    assert result.ax_bias.source_t == slope.source_t


def test_unknown_AY_correlation_bound_dominates_feasible_full_covariance():
    rng = np.random.default_rng(3281)
    for _ in range(100):
        a = rng.normal(size=(3, 3))
        actual = a @ a.T
        p = np.eye(10)
        p[np.ix_([2, 3], [2, 3])] = actual[1:, 1:]
        variance, bound = ay_correction_bound(actual[0, 0], p)
        assert np.linalg.eigvalsh(np.array(bound) - actual).min() >= -1e-10
        w = np.array([1., -1., -1.])
        assert variance >= w @ actual @ w - 1e-9
        # Gravity/bias cross terms are retained, not replaced with zero.
        assert bound[1][2] == 2 * p[2, 3]


@pytest.mark.parametrize('fault', ('projection', 'clock', 'expiry', 'missing_ay', 'owner', 'wheel_slip'))
def test_missing_or_violated_evidence_keeps_joint_outputs_unknown(fault):
    runtime = session()
    seen = False
    for k in range(651):
        sample, slope = record(k)
        if k == 500:
            if fault == 'projection':
                runtime.backend.pilot.evidence = replace(runtime.backend.evidence, bank_only_projection=False)
            if fault == 'expiry':
                runtime.backend.pilot.evidence = replace(runtime.backend.evidence, valid_until_t=4.99)
            if fault == 'owner':
                runtime.parameters = replace(runtime.parameters, owner='M3.illegal_writer')
        if k >= 500 and fault == 'missing_ay':
            sample = replace(sample, raw=replace(sample.raw, ay=Signal(None, False, sample.raw.t)))
        if k >= 500 and fault == 'wheel_slip':
            wheels = list(sample.raw.ego.wheels)
            wheels[0] = replace(wheels[0], value=wheels[0].value + 2.)
            sample = replace(sample, raw=replace(sample.raw, ego=replace(sample.raw.ego, wheels=tuple(wheels))))
        if k >= 500 and fault == 'clock':
            out = runtime.backend.step(sample, road_slope=slope, clock_id='wrong', parameters=runtime.parameters)
        else:
            out = runtime.step(sample, slope)
        if k < 500:
            seen |= out.ay_corr.available
        else:
            assert not out.native.valid and not out.ay_corr.available and not out.ay_bias.available
            assert out.ay_corr.value is out.ay_corr.variance is None
    assert seen


def test_50Hz_holds_and_epoch_reset_keep_original_support():
    runtime = session()
    for k in range(801):
        sample, slope = record(k, 50)
        if k >= 700:
            sample = replace(sample, m3_epoch=1)
        out = runtime.step(sample, slope)
        if 400 < k < 700 and k % 2:
            assert not out.bias_producer.ay_bias.updated
            assert out.ay_bias.source_t == pytest.approx(sample.raw.t - .01)
            assert out.ay_corr.source_t == sample.raw.ay.source_t
            assert out.ay_corr.target_t == sample.raw.t
        if k >= 700:
            assert out.m3_epoch == 1 and not out.ay_corr.available
    assert runtime.parameters.m3_epoch == 1 and runtime.parameters.version == 0
