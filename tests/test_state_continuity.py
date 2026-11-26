"""Short outlier recovery must not weaken source/evidence or sustained-slip guards."""
from dataclasses import fields, replace

import numpy as np
import pytest

from benchmarks.m3_end_to_end import synthetic_settings
from tests.test_integrated_state_b import record
from vde.ay_bias_pilot import AyBiasPilot, AyBiasResult
from vde.bias_removal import Signal
from vde.online_bias_pilot import OnlineBiasPilot
from vde.parameter_rls import CorneringRLS
from vde.state_continuity import ContinuousSession


def session():
    return ContinuousSession(synthetic_settings('straight'), record(0)[0], clock_id='test-clock', end_t=25.)


def wheel_fault(sample, amount=.208):
    wheels = list(sample.raw.ego.wheels)
    wheels[0] = replace(wheels[0], value=wheels[0].value + amount)
    return replace(sample, raw=replace(sample.raw, ego=replace(sample.raw.ego, wheels=tuple(wheels))))


def test_healthy_stream_is_exact_original_observer_not_a_smoothing_layer():
    runtime = session()
    original = AyBiasPilot(runtime.backend.settings, runtime.backend.evidence)
    for k in range(651):
        s, slope = record(k)
        out = runtime.step(s, slope).bias_producer
        before = original.step(s, road_slope=slope, clock_id='test-clock', parameters=runtime.parameters)
        assert AyBiasResult(**{f.name: getattr(out, f.name) for f in fields(AyBiasResult)}) == before


@pytest.mark.parametrize('rate', (50, 100))
def test_short_wheel_outlier_preserves_state_and_original_information(rate, monkeypatch):
    def forbidden(*a, **kw): raise AssertionError('M6 cannot be constructed')
    monkeypatch.setattr(CorneringRLS, '__init__', forbidden)
    runtime = session()
    accepted = OnlineBiasPilot(runtime.backend.evidence.sensors)
    anchor = None
    counts = None
    for k in range(551):
        s, slope = record(k, rate)
        if k in (500, 501): s = wheel_fault(s)
        out = runtime.step(s, slope)
        reference = accepted.step(s, road_slope=slope, clock_id='test-clock')
        assert out.bias_producer.accepted_biases == reference
        if k == 499:
            anchor = out.bias_producer
            counts = runtime.backend.pilot._ay_count, runtime.backend.pilot._wheel_count
        if k in (500, 501):
            p = out.bias_producer
            assert p.continuity == 'coasting' and p.source_updates == ()
            assert out.ay_bias.available and out.ay_corr.available and not out.native.valid
            assert not p.ay_bias.updated and p.ay_bias.quality == 'prediction'
            assert out.ay_corr.quality in ('degraded_model', 'degraded_uncertainty')
            assert 'predicted_bank_gravity_and_bias' in out.ay_corr.reason
            assert p.ay_bias.source_t == anchor.ay_bias.source_t
            assert p.wheel_information_t == anchor.wheel_information_t
            assert p.ay_bias.variance > anchor.ay_bias.variance
            assert (runtime.backend.pilot._ay_count, runtime.backend.pilot._wheel_count) == counts
            assert p.ay_bias.valid_until_t <= p.wheel_information_t + .06
            assert out.ay_corr.source_t == s.raw.ay.source_t and out.ay_corr.target_t == s.raw.t
        if k == 502:
            assert out.ay_corr.available and out.bias_producer.continuity == 'normal'
            assert runtime.backend.pilot._start == 0.  # No 3-second warmup restart.
        if out.native.covariance is not None:
            assert np.linalg.eigvalsh(out.native.covariance).min() >= -1e-9
        assert out.m6_locked and not out.learning_allowed


def test_sustained_mild_fault_expires_and_requires_real_requalification():
    runtime = session()
    for k in range(851):
        s, slope = record(k)
        if 500 <= k < 520: s = wheel_fault(s)
        out = runtime.step(s, slope)
        if k == 500: assert out.ay_corr.available
        if 505 <= k < 820:
            assert not out.ay_corr.available
        if k == 850: assert out.ay_corr.available


def test_ay_outlier_before_wheel_fault_invalidates_the_coast_anchor():
    runtime = session()
    for k in range(501):
        sample, slope = record(k)
        if k == 499:
            sample = replace(sample, raw=replace(sample.raw, ay=replace(sample.raw.ay, value=20.)))
        if k == 500:
            sample = wheel_fault(sample)
        out = runtime.step(sample, slope)
        if k == 498:
            assert out.ay_corr.available
        if k == 499:
            assert out.bias_producer.reason == 'AY_measurement_outlier'
    assert not out.ay_corr.available and not out.native.valid


def test_shared_wheel_yaw_fault_is_rejected_even_with_mild_interaxle_difference():
    runtime = session()
    for k in range(502):
        sample, slope = record(k)
        if k >= 500:
            sample = wheel_fault(sample)
            wheels = tuple(replace(w, value=w.value + offset) for w, offset in
                           zip(sample.raw.ego.wheels, (-2., 2., -2., 2.)))
            sample = replace(sample, raw=replace(sample.raw, ego=replace(sample.raw.ego, wheels=wheels)))
        out = runtime.step(sample, slope)
        if k == 500:
            assert out.bias_producer.continuity == 'rejected'
        if k >= 500:
            assert not out.ay_corr.available and not out.native.valid


@pytest.mark.parametrize('fault', ('large_slip', 'missing_ay', 'future_ay', 'relabel',
                                  'AY_spike', 'steer_envelope', 'expiry', 'owner', 'epoch',
                                  'clock', 'identity', 'projection'))
def test_coast_cannot_bypass_hard_guard_or_reset(fault):
    runtime = session()
    for k in range(502):
        s, slope = record(k)
        if k >= 500:
            s = wheel_fault(s, 2. if fault == 'large_slip' else .208)
            if fault == 'missing_ay': s = replace(s, raw=replace(s.raw, ay=Signal(None, False, s.raw.t)))
            if fault == 'future_ay': s = replace(s, raw=replace(s.raw, ay=replace(s.raw.ay, source_t=s.raw.t + .01)))
            if fault == 'relabel': s = replace(s, raw=replace(s.raw, ay=replace(s.raw.ay, source_t=4.99, value=.8)))
            if fault == 'AY_spike': s = replace(s, raw=replace(s.raw, ay=replace(s.raw.ay, value=100.)))
            if fault == 'steer_envelope': s = replace(s, steering_wheel_angle=replace(s.steering_wheel_angle, value=3.))
            if fault == 'expiry': runtime.backend.pilot.evidence = replace(runtime.backend.evidence, valid_until_t=4.99)
            if fault == 'owner': runtime.parameters = replace(runtime.parameters, owner='M3.illegal_writer')
            if fault == 'epoch': s = replace(s, m3_epoch=1)
            if fault == 'identity': s = replace(s, raw=replace(s.raw, frame_id=replace(s.raw.frame_id, sensor_epoch=1)))
            if fault == 'projection': runtime.backend.pilot.evidence = replace(runtime.backend.evidence, bank_only_projection=False)
        if k >= 500 and fault in ('clock', 'identity'):
            out = runtime.backend.step(s, road_slope=slope,
                clock_id='wrong-clock' if fault == 'clock' else 'test-clock', parameters=runtime.parameters)
        else: out = runtime.step(s, slope)
        if k >= 500:
            assert not out.ay_corr.available and not out.ay_bias.available and not out.native.valid
            assert out.ay_corr.value is out.ay_corr.variance is None


@pytest.mark.parametrize('observer', ('monitor', 'pilot'))
def test_model_contradiction_stays_latched_until_new_epoch(monkeypatch, observer):
    runtime = session()
    for k in range(501):
        s, slope = record(k)
        out = runtime.step(s, slope)
    assert out.ay_corr.available
    producer = getattr(runtime.backend, observer)
    original = producer.step
    def contradiction(*args, **kwargs):
        return replace(original(*args, **kwargs), reason='AY_bias_or_bank_model_domain')
    monkeypatch.setattr(producer, 'step', contradiction)
    s, slope = record(501)
    assert not runtime.step(s, slope).ay_corr.available
    monkeypatch.setattr(producer, 'step', original)
    s, slope = record(502)
    out = runtime.step(s, slope)
    assert not out.ay_corr.available and out.bias_producer.model_stop_reason
    s, slope = record(503)
    out = runtime.step(replace(s, m3_epoch=1), slope)
    assert not out.ay_corr.available and out.bias_producer.model_stop_reason is None
