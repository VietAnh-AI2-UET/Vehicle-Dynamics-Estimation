"""Typed protocol tests with a scripted mock M3, not a state estimator.

All numerical priors/caps are explicit test-only policy choices in SI.
"""

from dataclasses import FrozenInstanceError, fields, replace
from math import degrees, radians

import pytest

from vde.bias_removal import GateSample, Signal, StandstillGateConfig, WheelProfile, YawBiasConfig, YawBiasInitializer
from vde.bias_feedback import (
    AxisBiasEstimate, AxisFeedback, BiasFeedback, BiasFeedbackIntegrator,
    CorrectionMode, CorrectionSchema, FeedbackAction, FeedbackPolicy,
    FeedbackReason, FeedbackSchema, FrameId, M2InputFrame, UncertaintyKind,
)


@pytest.fixture
def initializer_config():
    gate = StandstillGateConfig(
        wheel_profile=WheelProfile.REQUIRED_ALL,
        vehicle_enter_mps=0.05, vehicle_exit_mps=0.10,
        wheel_enter_mps=0.04, wheel_exit_mps=0.08,
        entry_dwell_s=0.05, max_step_s=0.025,
        standstill_max_age_s=0.025, speed_max_age_s=0.025,
        yaw_max_age_s=0.025, yaw_window_samples=5, yaw_min_samples=5,
        yaw_min_span_s=0.04, yaw_max_range_radps=0.2, yaw_max_slope_radps2=10.0,
    )
    return YawBiasConfig(
        gate=gate, window_samples=21, min_samples=21, min_span_s=0.20,
        min_inliers=16, min_inlier_ratio=0.8, min_inlier_span_s=0.16,
        mad_scale_factor=1.4826, inlier_sigma_multiplier=3.5,
        inlier_floor_radps=0.0002, max_robust_scale_radps=0.001,
        min_half_inliers=4, max_half_shift_radps=0.0005, accel_max_age_s=0.025,
    )


@pytest.fixture
def policy():
    return FeedbackPolicy(
        coordinate_contract="test-specific-force-v1", cycle_period_s=0.01,
        timestamp_tolerance_s=1e-9, initial_yaw_variance_prior=radians(0.05) ** 2,
        r_variance_cap=radians(0.2) ** 2, ax_variance_cap=0.04, ay_variance_cap=0.04,
        r_max_abs_bias=radians(1.0), ax_max_abs_bias=0.5, ay_max_abs_bias=1.0,
    )


@pytest.fixture
def integrator(initializer_config, policy):
    return BiasFeedbackIntegrator(initializer_config, policy, session_id="run-A", sensor_epoch=0, m3_epoch=0)


def raw_frame(i, yaw=radians(0.3), *, moving=False, session="run-A", epoch=0,
              ax=0.1, ay=0.513, source_t=None, start_t=0.0):
    t = round(start_t + i / 100, 8)
    source = t if source_t is None else source_t
    speed = 10.0 if moving else 0.0
    ego = GateSample(t, Signal(not moving, True, source), Signal(speed, True, source),
                     Signal(yaw, True, source), tuple(Signal(speed, True, source) for _ in range(4)))
    return M2InputFrame(FrameId(session, epoch, i), t, "test-specific-force-v1", ego,
                        Signal(ax, True, source), Signal(ay, True, source))


def no_update(action=FeedbackAction.NO_UPDATE):
    return AxisFeedback(action, AxisBiasEstimate(None, False, False, None, UncertaintyKind.UNKNOWN, None, None))


class MockM3:
    """Only scripted total estimates and residual algebra; no GT runtime record."""

    def packet(self, frame, *, sequence, r=None, ax=None, ay=None, information_seq=None):
        def offer(axis, value):
            if value is None:
                return no_update()
            source_t = getattr(frame, axis).raw.source_t
            variance = radians(0.02) ** 2 if axis == "r" else 0.01
            return AxisFeedback(FeedbackAction.ESTIMATE, AxisBiasEstimate(
                value, True, True, variance, UncertaintyKind.FILTER_COVARIANCE,
                source_t, sequence if information_seq is None else information_seq,
            ))
        return BiasFeedback(
            FeedbackSchema.TOTAL_RAW_SI_V1, frame.coordinate_contract, 0,
            sequence, frame.frame_id, frame.t, frame.frame_id.cycle_id,
            frame.frame_id.cycle_id + 1, frame.offset_versions,
            offer("r", r), offer("ax", ax), offer("ay", ay),
        )

    @staticmethod
    def innovation(corrected_axis, prediction, total_bias):
        return corrected_axis.corrected_value - (prediction + total_bias - corrected_axis.applied_offset)


def initialized(integrator):
    for i in range(30):
        result = integrator.process(raw_frame(i))
    assert result.r.estimate_approved
    return result


def test_baseline_api_and_no_feedback_wrapper_equivalence(initializer_config, integrator):
    baseline = YawBiasInitializer(initializer_config)
    for i in range(50):
        raw = raw_frame(i, moving=i >= 30)
        legacy = baseline.update(raw.ego, ax=raw.ax, ay=raw.ay)
        result = integrator.process(raw)
        assert result.r.corrected_value == legacy.r_corrected
        assert result.ax.corrected_value == legacy.ax_corrected
        assert result.ay.corrected_value == legacy.ay_corrected
        assert result.initialization.bias_r == legacy.bias_r
        assert result.initialization.valid_yaw_bias == legacy.valid_yaw_bias
        assert result.initialization == legacy
    assert result.r.selected.uncertainty_kind is UncertaintyKind.MODEL_PRIOR


def test_initial_acceptance_and_unresolved_accelerometers(integrator):
    for i in range(30):
        frame = integrator.process(raw_frame(i))
        if i < 29:
            assert not frame.r.estimate_approved
            assert frame.r.applied_offset == 0
    assert frame.r.mode is CorrectionMode.INITIAL
    assert degrees(frame.r.applied_offset) == pytest.approx(0.30)
    assert frame.r.corrected_value == pytest.approx(0)
    for axis in (frame.ax, frame.ay):
        assert not axis.estimate_approved and axis.selected is None
        assert axis.applied_offset == 0 and not axis.correction_applied
        assert axis.corrected_value == axis.raw.value


def test_handover_next_cycle_no_double_subtraction_and_innovation(integrator):
    initialized(integrator)
    c30 = integrator.process(raw_frame(30, radians(1.32), moving=True))
    f30 = MockM3().packet(c30, sequence=1, r=radians(0.32))
    decision = integrator.stage_feedback(f30)
    assert decision.header_accepted and decision.r is FeedbackReason.STAGED
    assert decision.received_cycle == 30 and decision.eligible_cycle == 31
    assert degrees(c30.r.corrected_value) == pytest.approx(1.02)
    c31 = integrator.process(raw_frame(31, radians(1.32), moving=True))
    assert c31.r.mode is CorrectionMode.M3
    assert degrees(c31.r.applied_offset) == pytest.approx(0.32)
    assert degrees(c31.r.corrected_value) == pytest.approx(1.0)
    assert degrees(c31.initialization.bias_r) == pytest.approx(0.3)
    assert c31.r.offset_version > c30.r.offset_version
    assert c31.r.source_packet == (0, 1)
    for c in (c30, c31):
        axis = c.r
        assert axis.corrected_value == axis.raw.value - axis.applied_offset
        raw_innovation = axis.raw.value - radians(1.0) - radians(0.32)
        assert MockM3.innovation(axis, radians(1.0), radians(0.32)) == pytest.approx(raw_innovation)
    with pytest.raises(FrozenInstanceError):
        c30.r.applied_offset = 1.0
    with pytest.raises(FrozenInstanceError):
        c30.t = 99.0


def test_m3_single_cycle_no_hold_or_automatic_initial_fallback(integrator):
    initialized(integrator)
    prior = integrator.process(raw_frame(30, radians(1.32), moving=True))
    integrator.stage_feedback(MockM3().packet(prior, sequence=1, r=radians(0.32)))
    assert integrator.process(raw_frame(31, moving=True)).r.mode is CorrectionMode.M3
    frame = integrator.process(raw_frame(32, radians(1.32), moving=True))
    assert frame.r.mode is CorrectionMode.PASSTHROUGH
    assert frame.r.approval_reason is FeedbackReason.FRESH_FEEDBACK_REQUIRED
    assert frame.r.corrected_value == radians(1.32)
    assert not frame.r.estimate_approved
    assert frame.initialization.valid_yaw_bias  # Preserved baseline, not selected fallback.


def test_per_axis_validity_and_unknown_observability(integrator):
    previous = integrator.process(raw_frame(0))
    packet = MockM3().packet(previous, sequence=1, r=radians(0.32), ax=0.1, ay=0.513)
    packet = replace(packet, ay=replace(packet.ay, estimate=replace(packet.ay.estimate, observable=False)))
    decision = integrator.stage_feedback(packet)
    assert decision.r is FeedbackReason.STAGED
    assert decision.ax is FeedbackReason.STAGED
    assert decision.ay is FeedbackReason.UNOBSERVABLE
    current = integrator.process(raw_frame(1))
    assert current.r.estimate_approved and current.ax.estimate_approved
    assert current.ax.corrected_value == 0
    assert not current.ay.estimate_approved
    assert current.ay.corrected_value == 0.513


@pytest.mark.parametrize("field,value,reason", [
    ("value", None, FeedbackReason.NON_FINITE),
    ("value", float("nan"), FeedbackReason.NON_FINITE),
    ("value", float("inf"), FeedbackReason.NON_FINITE),
    ("value", 1e308, FeedbackReason.OUT_OF_RANGE),
    ("valid", False, FeedbackReason.INVALID_AXIS),
    ("observable", None, FeedbackReason.UNOBSERVABLE),
    ("variance", None, FeedbackReason.INVALID_VARIANCE),
    ("variance", 0, FeedbackReason.INVALID_VARIANCE),
    ("variance", -1, FeedbackReason.INVALID_VARIANCE),
    ("variance", float("nan"), FeedbackReason.INVALID_VARIANCE),
    ("variance", 1, FeedbackReason.EXCESS_VARIANCE),
    ("uncertainty_kind", UncertaintyKind.UNKNOWN, FeedbackReason.UNKNOWN_UNCERTAINTY),
    ("uncertainty_kind", UncertaintyKind.MODEL_PRIOR, FeedbackReason.UNKNOWN_UNCERTAINTY),
    ("information_t", None, FeedbackReason.INVALID_INFORMATION),
    ("information_t", 0.01, FeedbackReason.INVALID_INFORMATION),
    ("information_seq", None, FeedbackReason.INVALID_INFORMATION),
])
def test_invalid_axis_fails_closed(integrator, field, value, reason):
    frame = integrator.process(raw_frame(0))
    packet = MockM3().packet(frame, sequence=1, r=0.005)
    packet = replace(packet, r=replace(packet.r, estimate=replace(packet.r.estimate, **{field: value})))
    assert integrator.stage_feedback(packet).r is reason
    current = integrator.process(raw_frame(1))
    assert not current.r.estimate_approved and current.r.applied_offset == 0


@pytest.mark.parametrize("change,reason", [
    ({"schema": "residual_bias"}, FeedbackReason.WRONG_SCHEMA),
    ({"coordinate_contract": "other"}, FeedbackReason.WRONG_COORDINATES),
    ({"based_on": FrameId("other", 0, 0)}, FeedbackReason.WRONG_SESSION),
    ({"based_on": FrameId("run-A", 1, 0)}, FeedbackReason.WRONG_SENSOR_EPOCH),
    ({"based_on": FrameId("run-A", 0, 4)}, FeedbackReason.UNKNOWN_FRAME),
    ({"m3_epoch": 1}, FeedbackReason.WRONG_M3_EPOCH),
    ({"not_before_cycle": 0}, FeedbackReason.INVALID_TIMING),
    ({"not_before_cycle": 2}, FeedbackReason.INVALID_TIMING),
    ({"produced_cycle": 1}, FeedbackReason.INVALID_TIMING),
    ({"state_t": 1.0}, FeedbackReason.INVALID_TIMING),
    ({"basis_offset_versions": (99, 99, 99)}, FeedbackReason.OFFSET_ECHO_MISMATCH),
])
def test_header_rejection(integrator, change, reason):
    frame = integrator.process(raw_frame(0))
    packet = replace(MockM3().packet(frame, sequence=1, r=0.005), **change)
    decision = integrator.stage_feedback(packet)
    assert not decision.header_accepted and decision.reason is reason
    assert not integrator.process(raw_frame(1)).r.estimate_approved


def test_replay_and_out_of_order(integrator):
    frame = integrator.process(raw_frame(0))
    packet = MockM3().packet(frame, sequence=2, r=0.005)
    assert integrator.stage_feedback(packet).r is FeedbackReason.STAGED
    assert integrator.stage_feedback(packet).reason is FeedbackReason.DUPLICATE
    assert integrator.stage_feedback(replace(packet, sequence=1)).reason is FeedbackReason.OUT_OF_ORDER
    assert integrator.process(raw_frame(1)).r.estimate_approved
    assert integrator.stage_feedback(packet).reason is FeedbackReason.STALE_REFERENCE


def test_repeated_publication_cannot_refresh_information(integrator):
    frame = integrator.process(raw_frame(0))
    packet = MockM3().packet(frame, sequence=1, r=0.005)
    integrator.stage_feedback(packet)
    # A new publication sequence is not a new sensor observation.
    repeated = replace(packet, sequence=2)
    assert integrator.stage_feedback(repeated).r is FeedbackReason.REPEATED_INFORMATION
    assert not integrator.process(raw_frame(1)).r.estimate_approved


def test_timestamp_roundoff_cannot_fake_new_source_evidence(integrator):
    frame = integrator.process(raw_frame(0))
    first = MockM3().packet(frame, sequence=1, r=0.005)
    assert integrator.stage_feedback(first).r is FeedbackReason.STAGED
    altered = replace(first, sequence=2, r=replace(first.r, estimate=replace(
        first.r.estimate, information_t=0.5e-9, information_seq=2)))
    assert integrator.stage_feedback(altered).r is FeedbackReason.REPEATED_INFORMATION
    assert not integrator.process(raw_frame(1)).r.estimate_approved


def test_initial_estimate_is_subject_to_explicit_integration_magnitude_cap(integrator):
    for i in range(30):
        frame = integrator.process(raw_frame(i, radians(3.0)))
    assert frame.initialization.valid_yaw_bias  # Baseline remains unchanged.
    assert not frame.r.estimate_approved
    assert frame.r.approval_reason is FeedbackReason.OUT_OF_RANGE
    assert frame.r.corrected_value == radians(3.0)


def test_held_source_on_next_frame_cannot_create_valid_feedback(integrator):
    frame = integrator.process(raw_frame(0))
    integrator.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005))
    next_frame = integrator.process(raw_frame(1, source_t=0.0))
    packet = MockM3().packet(next_frame, sequence=2, r=0.005)
    assert integrator.stage_feedback(packet).r is FeedbackReason.REPEATED_INFORMATION
    assert not integrator.process(raw_frame(2)).r.estimate_approved


def test_fresh_evidence_can_continue_feedback_without_hold(integrator):
    frame = integrator.process(raw_frame(0))
    version = None
    for i in range(1, 50):
        assert integrator.stage_feedback(MockM3().packet(frame, sequence=i, r=0.005)).r is FeedbackReason.STAGED
        frame = integrator.process(raw_frame(i))
        assert frame.r.mode is CorrectionMode.M3
        if version is not None:
            assert frame.r.offset_version == version
        version = frame.r.offset_version
    assert len(integrator._pending) == 0
    assert len(integrator._last_information) == 1


def test_bad_current_measurement_cannot_manufacture_valid_correction(integrator):
    frame = integrator.process(raw_frame(0))
    integrator.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005, ax=0.1))
    raw = raw_frame(1)
    raw = replace(raw, ego=replace(raw.ego, r=Signal(float("nan"), True, 0.01)))
    frame = integrator.process(raw)
    assert frame.r.estimate_approved and not frame.r.sample_valid
    assert frame.r.corrected_value is None and frame.r.applied_offset is None
    assert not frame.r.correction_applied
    assert frame.ax.sample_valid and frame.ax.corrected_value == 0


def test_reset_isolates_inflight_and_initial_metadata(integrator):
    initialized(integrator)
    old_frame = integrator.process(raw_frame(30))
    packet = MockM3().packet(old_frame, sequence=9, r=0.005)
    integrator.stage_feedback(packet)
    integrator.reset(session_id="run-A", sensor_epoch=1, m3_epoch=0)
    assert integrator.stage_feedback(packet).reason is FeedbackReason.WRONG_SENSOR_EPOCH
    for i in range(30):
        result = integrator.process(raw_frame(i, yaw=-radians(0.3), epoch=1, start_t=10.0))
    assert result.r.mode is CorrectionMode.INITIAL
    assert result.r.selected.information_t == 10.29
    assert degrees(result.r.applied_offset) == pytest.approx(-0.3)
    integrator.reset(session_id="run-B", sensor_epoch=0, m3_epoch=0)
    assert integrator.stage_feedback(packet).reason is FeedbackReason.WRONG_SESSION
    with pytest.raises(ValueError):
        integrator.reset(session_id="run-B", sensor_epoch=0, m3_epoch=1)


def test_no_reprocessing_same_cycle_or_time_discontinuity(integrator):
    first = integrator.process(raw_frame(0))
    integrator.stage_feedback(MockM3().packet(first, sequence=1, r=0.005))
    with pytest.raises(ValueError):
        integrator.process(raw_frame(0))
    with pytest.raises(ValueError, match="reset"):
        integrator.process(raw_frame(1))
    assert first.r.applied_offset == 0
    assert not integrator._pending


def test_revoke_does_not_restore_initial_fallback(integrator):
    frame = initialized(integrator)
    packet = MockM3().packet(frame, sequence=1)
    packet = replace(packet, r=no_update(FeedbackAction.REVOKE))
    assert integrator.stage_feedback(packet).r is FeedbackReason.REVOKED
    frame = integrator.process(raw_frame(30))
    assert frame.r.approval_reason is FeedbackReason.REVOKED
    assert not frame.r.estimate_approved
    assert not integrator.process(raw_frame(31)).r.estimate_approved


def test_causal_prefix_and_no_reference_fields(initializer_config, policy):
    def run(count):
        wrapper = BiasFeedbackIntegrator(initializer_config, policy, session_id="run-A", sensor_epoch=0, m3_epoch=0)
        outputs = []
        for i in range(count):
            frame = wrapper.process(raw_frame(i))
            outputs.append(frame)
            if i >= 29:
                wrapper.stage_feedback(MockM3().packet(frame, sequence=i, r=radians(0.32)))
        return outputs
    assert run(40) == run(60)[:40]
    assert run(40) == run(40)
    for record in (FrameId, M2InputFrame, AxisBiasEstimate, BiasFeedback):
        assert not any("ref" in f.name or "gt" in f.name for f in fields(record))
    with pytest.raises(TypeError):
        AxisBiasEstimate(value=0.3, valid=True, observable=True, variance=0.1,
                         uncertainty_kind=UncertaintyKind.FILTER_COVARIANCE,
                         information_t=0.0, information_seq=0, bias_ref=0.3)


@pytest.mark.parametrize("bias", [0.0, -radians(0.32)])
def test_approved_zero_and_negative_total_bias(integrator, bias):
    previous = integrator.process(raw_frame(0))
    integrator.stage_feedback(MockM3().packet(previous, sequence=1, r=bias))
    frame = integrator.process(raw_frame(1))
    assert frame.r.estimate_approved and frame.r.correction_applied
    assert frame.r.applied_offset == bias
    assert frame.r.corrected_value == frame.r.raw.value - bias


def test_header_rejected_before_any_frame(integrator, initializer_config, policy):
    other = BiasFeedbackIntegrator(initializer_config, policy, session_id="run-A", sensor_epoch=0, m3_epoch=0)
    packet = MockM3().packet(other.process(raw_frame(0)), sequence=1, r=0.005)
    assert integrator.stage_feedback(packet).reason is FeedbackReason.UNKNOWN_FRAME
    assert integrator.stage_feedback({"bias_ref": 1.0}).reason is FeedbackReason.MALFORMED


def test_bad_new_axis_cancels_pending_and_repeat_does_not_refresh(integrator):
    previous = integrator.process(raw_frame(0))
    first = MockM3().packet(previous, sequence=1, r=0.005, ax=0.1)
    integrator.stage_feedback(first)
    second = replace(first, sequence=2,
                     r=replace(first.r, estimate=replace(first.r.estimate, observable=False)),
                     ax=replace(first.ax, estimate=replace(first.ax.estimate, information_seq=2)))
    # Both repeated source publications must fail despite new sequence IDs.
    decision = integrator.stage_feedback(second)
    assert decision.r is FeedbackReason.UNOBSERVABLE
    assert decision.ax is FeedbackReason.REPEATED_INFORMATION
    frame = integrator.process(raw_frame(1))
    assert not frame.r.estimate_approved and not frame.ax.estimate_approved


@pytest.mark.parametrize("change", [
    {"t": 0.0}, {"t": 0.02}, {"coordinate_contract": "other"},
    {"frame_id": FrameId("run-A", 0, 2)},
])
def test_bad_process_frame_drops_inflight_and_requires_reset(integrator, change):
    first = integrator.process(raw_frame(0))
    packet = MockM3().packet(first, sequence=1, r=0.005)
    integrator.stage_feedback(packet)
    with pytest.raises(ValueError):
        integrator.process(replace(raw_frame(1), **change))
    assert not integrator._pending
    assert integrator.stage_feedback(packet).reason is FeedbackReason.RESET_REQUIRED


def test_frame_records_reject_nested_mutable_input(integrator):
    raw = raw_frame(0)
    with pytest.raises(ValueError, match="immutable"):
        integrator.process(replace(raw, ego=replace(raw.ego, wheels=list(raw.ego.wheels))))


def test_feedback_correction_overflow_does_not_fabricate_measurement(initializer_config, policy):
    # Explicit extreme-only test policy; normal test policy rejects this offer.
    integrator = BiasFeedbackIntegrator(initializer_config, replace(policy, r_max_abs_bias=1e308),
                                       session_id="run-A", sensor_epoch=0, m3_epoch=0)
    previous = integrator.process(raw_frame(0))
    assert integrator.stage_feedback(MockM3().packet(previous, sequence=1, r=1e308)).r is FeedbackReason.STAGED
    frame = integrator.process(raw_frame(1, -1.1e308))
    assert frame.r.estimate_approved and not frame.r.sample_valid
    assert frame.r.corrected_value is None and frame.r.applied_offset is None
    assert frame.r.measurement_reason == "non_finite_correction"


def test_bounded_mailbox_and_version_state(integrator):
    frame = integrator.process(raw_frame(0))
    for i in range(1, 1001):
        packet = MockM3().packet(frame, sequence=i, r=0.005, ax=0.1, ay=0.2)
        integrator.stage_feedback(packet)
        assert len(integrator._pending) <= 3
        assert len(integrator._last_information) <= 3
        frame = integrator.process(raw_frame(i))
    assert integrator._last_frame is frame
    assert set(integrator._versions) == {"r", "ax", "ay"}


@pytest.mark.parametrize("change", [
    {"r_variance_cap": 0}, {"timestamp_tolerance_s": 0.01},
    {"cycle_period_s": 0.02}, {"initial_yaw_variance_prior": 1},
    {"ax_variance_cap": float("inf")}, {"coordinate_contract": ""},
])
def test_invalid_policy(policy, change):
    with pytest.raises(ValueError):
        replace(policy, **change)
