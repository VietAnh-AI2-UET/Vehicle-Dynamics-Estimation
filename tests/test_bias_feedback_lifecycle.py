"""Full-contract protocol tests with explicit synthetic policy parameters."""

from dataclasses import replace
from math import radians

import pytest

from tests.test_bias_feedback_contract import initializer_config, policy, raw_frame, MockM3 as LegacyMockM3, no_update
from vde.bias_feedback import (
    AxisLifecyclePolicy, BiasFeedbackIntegrator, CorrectionMode, FeedbackAction,
    FeedbackLifecyclePolicy, FeedbackReason, RevocationReason,
    EvidenceRef, EvidenceSignal,
    FrameId, SeedId,
)


class MockM3(LegacyMockM3):
    def packet(self, frame, **kwargs):
        packet = replace(super().packet(frame, **kwargs), m3_epoch=frame.m3_epoch)
        for axis in ("r", "ax", "ay"):
            proposal = getattr(packet, axis)
            if proposal.action is FeedbackAction.ESTIMATE:
                ref = EvidenceRef(frame.frame_id, EvidenceSignal(axis), getattr(frame, axis).raw.source_t)
                packet = replace(packet, **{axis: replace(proposal, estimate=replace(proposal.estimate, evidence=(ref,)))})
        return packet


@pytest.fixture
def lifecycle():
    axis = AxisLifecyclePolicy(
        max_state_age_s=0.10, max_information_age_s=0.10, max_hold_s=0.03,
        variance_floor=1e-10, variance_growth_rate=1e-9, max_offset_step=1.0,
        handover_confirmations=1,
    )
    return FeedbackLifecyclePolicy(axis, axis, axis, initial_max_age_s=0.20,
                                   initial_variance_cap=0.001,
                                   initial_variance_growth_rate=1e-9,
                                   max_feedback_lag_cycles=5, history_capacity=8)


def wrapper(initializer_config, policy, lifecycle):
    return BiasFeedbackIntegrator(initializer_config, policy, session_id="run-A", sensor_epoch=0,
                                  m3_epoch=0, lifecycle=lifecycle)


def calibrate(obj):
    for i in range(30):
        frame = obj.process(raw_frame(i))
    return frame


def test_phase1_initial_m3_hold_fallback_expired(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    frame = obj.process(raw_frame(30, radians(1.32), moving=True))
    assert frame.r.mode is CorrectionMode.INITIAL
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=radians(0.32)))
    frame = obj.process(raw_frame(31, radians(1.32), moving=True))
    assert frame.r.mode is CorrectionMode.M3
    assert frame.r.corrected_value == pytest.approx(radians(1.0))
    version = frame.r.offset_version
    for i in (32, 33, 34):
        frame = obj.process(raw_frame(i, radians(1.32), moving=True))
        assert frame.r.mode is CorrectionMode.HOLD_M3
        assert frame.r.offset_version == version
    frame = obj.process(raw_frame(35, radians(1.32), moving=True))
    assert frame.r.mode is CorrectionMode.INITIAL_FALLBACK
    assert frame.r.expiry_reason is FeedbackReason.HOLD_EXPIRED
    assert frame.r.corrected_value == pytest.approx(radians(1.02))
    for i in range(36, 51):
        frame = obj.process(raw_frame(i, radians(1.32), moving=True))
    assert frame.r.approval_reason is FeedbackReason.EXPIRED
    assert not frame.r.estimate_approved and frame.r.applied_offset == 0


@pytest.mark.parametrize("field,expected", [
    ("max_state_age_s", FeedbackReason.STATE_EXPIRED),
    ("max_information_age_s", FeedbackReason.INFORMATION_EXPIRED),
    ("max_hold_s", FeedbackReason.HOLD_EXPIRED),
])
def test_phase1_each_age_limit_independent(initializer_config, policy, lifecycle, field, expected):
    axis = replace(lifecycle.r, max_state_age_s=1, max_information_age_s=1, max_hold_s=1)
    axis = replace(axis, **{field: 0.015})
    obj = wrapper(initializer_config, policy, replace(lifecycle, r=axis))
    frame = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005))
    obj.process(raw_frame(1))
    frame = obj.process(raw_frame(2))
    if field == "max_hold_s":
        assert frame.r.estimate_approved
        frame = obj.process(raw_frame(3))
    assert not frame.r.estimate_approved
    assert frame.r.expiry_reason is expected


def test_phase1_variance_growth_uses_anchor_not_compounding(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    first = obj.process(raw_frame(0))
    packet = MockM3().packet(first, sequence=1, r=0.005)
    obj.stage_feedback(packet)
    for i in range(1, 5):
        frame = obj.process(raw_frame(i))
        assert frame.r.selected.variance == pytest.approx(packet.r.estimate.variance + 1e-9 * i / 100)


def test_phase1_no_update_retains_hold_and_invalid_samples_stay_invalid(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005, ax=0.1))
    frame = obj.process(raw_frame(1))
    obj.stage_feedback(MockM3().packet(frame, sequence=2))
    raw = raw_frame(2)
    raw = replace(raw, ego=replace(raw.ego, r=None))
    frame = obj.process(raw)
    assert frame.r.estimate_approved and not frame.r.sample_valid
    assert frame.r.corrected_value is None and frame.r.applied_offset is None
    assert frame.ax.mode is CorrectionMode.HOLD_M3
    assert not frame.ay.estimate_approved


def test_phase1_variance_expiry(initializer_config, policy, lifecycle):
    axis = replace(lifecycle.r, variance_growth_rate=0.01)
    obj = wrapper(initializer_config, policy, replace(lifecycle, r=axis))
    frame = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005))
    frame = obj.process(raw_frame(1))
    assert not frame.r.estimate_approved
    assert frame.r.expiry_reason is FeedbackReason.VARIANCE_EXPIRED


def test_phase1_revocation_preserves_only_independent_yaw_fallback(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = calibrate(obj)
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005, ax=0.1))
    frame = obj.process(raw_frame(30))
    packet = MockM3().packet(frame, sequence=2)
    revoke = replace(no_update(FeedbackAction.REVOKE), reason=RevocationReason.UNOBSERVABLE)
    obj.stage_feedback(replace(packet, r=revoke, ax=revoke))
    frame = obj.process(raw_frame(31))
    assert frame.r.mode is CorrectionMode.INITIAL_FALLBACK
    assert not frame.ax.estimate_approved


def test_phase2_delayed_feedback_and_old_offset_echo(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    first = obj.process(raw_frame(0))
    packet = MockM3().packet(first, sequence=1, r=0.005)
    issued = [first, obj.process(raw_frame(1)), obj.process(raw_frame(2))]
    decision = obj.stage_feedback(packet)
    assert decision.eligible_cycle == 3 and decision.r is FeedbackReason.STAGED
    result = obj.process(raw_frame(3))
    assert result.r.mode is CorrectionMode.M3 and result.r.applied_offset == 0.005
    assert all(not f.r.estimate_approved for f in issued)
    assert obj.stage_feedback(packet).reason is FeedbackReason.DUPLICATE


def test_phase2_lag_limit_and_history_bound(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    packet = MockM3().packet(obj.process(raw_frame(0)), sequence=1, r=0.005)
    for i in range(1, 30):
        obj.process(raw_frame(i))
        assert len(obj._history) <= lifecycle.history_capacity
    assert obj.stage_feedback(packet).reason is FeedbackReason.STALE_REFERENCE


def test_phase2_independent_mailbox_merge_and_revocation(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    first = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(first, sequence=1, r=0.005))
    # NO_UPDATE for yaw must not erase its earlier pending offer.
    obj.stage_feedback(MockM3().packet(first, sequence=2, ax=0.1))
    current = obj.process(raw_frame(1))
    assert current.r.estimate_approved and current.ax.estimate_approved
    packet = MockM3().packet(current, sequence=3)
    revoke = replace(no_update(FeedbackAction.REVOKE), reason=RevocationReason.UNOBSERVABLE)
    obj.stage_feedback(replace(packet, r=revoke))
    current = obj.process(raw_frame(2))
    assert not current.r.estimate_approved
    assert current.ax.mode is CorrectionMode.HOLD_M3


def test_phase2_out_of_order_posterior_and_wrong_echo(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    old = obj.process(raw_frame(0))
    current = obj.process(raw_frame(1))
    obj.stage_feedback(MockM3().packet(current, sequence=1, r=0.005))
    delayed = MockM3().packet(old, sequence=2, r=0.006)
    assert obj.stage_feedback(delayed).r is FeedbackReason.OUT_OF_ORDER
    wrong = replace(MockM3().packet(current, sequence=3), basis_offset_versions=(999, 0, 0))
    assert obj.stage_feedback(wrong).reason is FeedbackReason.OFFSET_ECHO_MISMATCH


def test_phase2_prediction_does_not_renew_information_or_hold(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(current, sequence=1, r=0.005))
    current = obj.process(raw_frame(1))
    anchor = current.r.information_approved_t
    for i in range(2, 5):
        packet = MockM3().packet(current, sequence=i, r=0.005)
        # Fresh posterior time, old bias evidence, propagated covariance.
        packet = replace(packet, r=replace(packet.r, estimate=current.r.selected))
        assert obj.stage_feedback(packet).r is FeedbackReason.PREDICTION_ONLY
        current = obj.process(raw_frame(i))
        assert current.r.mode is CorrectionMode.HOLD_M3
        assert current.r.information_approved_t == anchor
        assert current.r.selected.information_t == 0
    packet = MockM3().packet(current, sequence=5, r=0.005)
    packet = replace(packet, r=replace(packet.r, estimate=current.r.selected))
    obj.stage_feedback(packet)
    current = obj.process(raw_frame(5))
    assert not current.r.estimate_approved
    assert current.r.expiry_reason is FeedbackReason.HOLD_EXPIRED


def test_phase2_prediction_covariance_cannot_shrink(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(current, sequence=1, r=0.005))
    current = obj.process(raw_frame(1))
    packet = MockM3().packet(current, sequence=2, r=0.005)
    packet = replace(packet, r=replace(packet.r, estimate=replace(current.r.selected, variance=1e-12)))
    assert obj.stage_feedback(packet).r is FeedbackReason.PREDICTION_VARIANCE


def test_phase2_cross_signal_evidence_and_reuse_rejection(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = obj.process(raw_frame(0))
    packet = MockM3().packet(current, sequence=1, r=0.005)
    speed = EvidenceRef(current.frame_id, EvidenceSignal.V, 0.0)
    packet = replace(packet, r=replace(packet.r, estimate=replace(packet.r.estimate, evidence=(speed,))))
    assert obj.stage_feedback(packet).r is FeedbackReason.STAGED
    current = obj.process(raw_frame(1, source_t=0.0))
    repeated = MockM3().packet(current, sequence=2, r=0.005)
    speed = EvidenceRef(current.frame_id, EvidenceSignal.V, 0.0)
    repeated = replace(repeated, r=replace(repeated.r, estimate=replace(repeated.r.estimate, evidence=(speed,))))
    assert obj.stage_feedback(repeated).r is FeedbackReason.REPEATED_INFORMATION


def test_phase2_handover_confirmations_need_advancing_evidence(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, replace(lifecycle, r=replace(lifecycle.r, handover_confirmations=2)))
    current = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(current, sequence=1, r=0.005))
    current = obj.process(raw_frame(1))
    assert not current.r.estimate_approved
    assert current.r.expiry_reason is FeedbackReason.CONFIRMING
    obj.stage_feedback(MockM3().packet(current, sequence=2, r=0.005))
    assert obj.process(raw_frame(2)).r.mode is CorrectionMode.M3


def test_phase2_missing_evidence_fails_closed(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = obj.process(raw_frame(0))
    packet = LegacyMockM3().packet(current, sequence=1, r=0.005)
    assert obj.stage_feedback(packet).r is FeedbackReason.INVALID_INFORMATION


def test_phase3_seed_consumption_and_bootstrap_barrier(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = calibrate(obj)
    seed = obj.offer_seed()
    assert obj.offer_seed() is seed
    assert seed.r.value == pytest.approx(radians(0.3))
    assert seed.r.variance == pytest.approx(policy.initial_yaw_variance_prior)
    assert not seed.ax.valid and seed.ax.value is None
    assert not seed.ay.valid and seed.ay.value is None
    obj.acknowledge_seed(seed.seed_id)
    with pytest.raises(ValueError):
        obj.acknowledge_seed(seed.seed_id)
    assert obj.offer_seed() is None
    inputs = obj.prepare_m3_input()
    assert inputs.bootstrap_barrier and not inputs.update_sources
    with pytest.raises(ValueError):
        obj.prepare_m3_input()
    current = obj.process(raw_frame(30))
    inputs = obj.prepare_m3_input()
    assert not inputs.bootstrap_barrier
    assert EvidenceSignal.R in {ref.signal for ref in inputs.update_sources}


def test_phase3_seed_evidence_cannot_be_reassimilated(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibration = calibrate(obj)
    seed = obj.offer_seed()
    obj.acknowledge_seed(seed.seed_id)
    current = obj.process(raw_frame(30))
    packet = MockM3().packet(current, sequence=1, r=0.005)
    reused = EvidenceRef(calibration.frame_id, EvidenceSignal.R, 0.29)
    packet = replace(packet, r=replace(packet.r, estimate=replace(
        packet.r.estimate, evidence=(reused,), information_t=0.29)))
    assert obj.stage_feedback(packet).r is FeedbackReason.CALIBRATION_EVIDENCE_REUSED
    packet = MockM3().packet(current, sequence=2, r=0.005)
    assert obj.stage_feedback(packet).r is FeedbackReason.STAGED


def test_phase3_50hz_seed_cutoff_and_update_dedup(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    for i in range(55):
        obj.process(raw_frame(i, source_t=round((i // 2) * 0.02, 8)))
    seed = obj.offer_seed()
    assert seed.r_last_source_t == 0.54
    obj.acknowledge_seed(seed.seed_id)
    obj.prepare_m3_input()
    obj.process(raw_frame(55, source_t=0.54))
    update = obj.prepare_m3_input()
    assert EvidenceSignal.R not in {ref.signal for ref in update.update_sources}
    obj.process(raw_frame(56, source_t=0.56))
    assert EvidenceSignal.R in {ref.signal for ref in obj.prepare_m3_input().update_sources}


def test_phase3_m3_only_reset_preserves_seed_lease_not_feedback(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = calibrate(obj)
    old_seed = obj.offer_seed()
    obj.acknowledge_seed(old_seed.seed_id)
    current = obj.process(raw_frame(30))
    old_packet = MockM3().packet(current, sequence=1, r=0.005)
    obj.stage_feedback(old_packet)
    obj.reset_m3(m3_epoch=1)
    assert obj.stage_feedback(old_packet).reason is FeedbackReason.WRONG_M3_EPOCH
    assert obj.stage_feedback(replace(old_packet, m3_epoch=1)).reason is FeedbackReason.RESET_BARRIER
    with pytest.raises(ValueError):
        obj.prepare_m3_input()
    with pytest.raises(ValueError):
        obj.acknowledge_seed(old_seed.seed_id)
    seed = obj.offer_seed()
    assert seed.seed_id != old_seed.seed_id
    assert seed.r_last_source_t == old_seed.r_last_source_t
    obj.acknowledge_seed(seed.seed_id)
    current = obj.process(raw_frame(31))
    assert current.r.mode is CorrectionMode.INITIAL
    assert obj.prepare_m3_input().measurements is current


def test_phase3_running_m3_does_not_accept_late_seed(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    obj.process(raw_frame(0))
    obj.prepare_m3_input()  # Explicitly starts without a seed.
    for i in range(1, 30):
        obj.process(raw_frame(i))
    assert obj.offer_seed() is None
    obj.reset_m3(m3_epoch=1)
    assert obj.offer_seed() is not None


def test_phase3_expired_seed_not_revived_by_m3_reset(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    seed = obj.offer_seed()
    for i in range(30, 51):
        obj.process(raw_frame(i))
    with pytest.raises(ValueError):
        obj.acknowledge_seed(seed.seed_id)
    obj.reset_m3(m3_epoch=1)
    assert obj.offer_seed() is None


def test_phase3_global_reset_rejects_seed_and_packet_from_old_session(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    current = calibrate(obj)
    seed = obj.offer_seed()
    packet = MockM3().packet(current, sequence=1, r=0.005)
    obj.stage_feedback(packet)
    obj.reset(session_id="run-B", sensor_epoch=0, m3_epoch=0)
    assert obj.stage_feedback(packet).reason is FeedbackReason.WRONG_SESSION
    with pytest.raises(ValueError):
        obj.acknowledge_seed(seed.seed_id)
    assert obj.offer_seed() is None
    current = obj.process(raw_frame(0, session="run-B"))
    assert not current.r.estimate_approved


def test_phase3_clock_barrier_requires_global_reset(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    obj.process(raw_frame(0))
    with pytest.raises(ValueError):
        obj.process(raw_frame(2))
    with pytest.raises(ValueError):
        obj.reset_m3(m3_epoch=1)
    with pytest.raises(ValueError):
        obj.offer_seed()
    obj.reset(session_id="run-A", sensor_epoch=1, m3_epoch=1)
    assert obj.process(raw_frame(0, epoch=1)).frame_id.sensor_epoch == 1


def test_phase4_innovation_equivalence_every_authority_transition(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    frame = obj.process(raw_frame(30, radians(1.32), moving=True))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=radians(0.32)))
    seen = {frame.r.mode}
    for i in range(31, 52):
        frame = obj.process(raw_frame(i, radians(1.32), moving=True))
        seen.add(frame.r.mode)
        axis = frame.r
        assert axis.corrected_value == axis.raw.value - axis.applied_offset
        raw_residual = axis.raw.value - radians(1.0) - radians(0.32)
        corrected_residual = axis.corrected_value - (radians(1.0) + radians(0.32) - axis.applied_offset)
        assert corrected_residual == pytest.approx(raw_residual, abs=1e-15)
    assert seen == {CorrectionMode.INITIAL, CorrectionMode.M3, CorrectionMode.HOLD_M3,
                    CorrectionMode.INITIAL_FALLBACK, CorrectionMode.PASSTHROUGH}


def test_phase4_step_rejection_no_clipping_or_lease_refresh(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, replace(lifecycle, r=replace(lifecycle.r, max_offset_step=0.002)))
    calibrate(obj)
    frame = obj.process(raw_frame(30))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=radians(0.32)))
    frame = obj.process(raw_frame(31))
    anchor = frame.r.information_approved_t
    obj.stage_feedback(MockM3().packet(frame, sequence=2, r=radians(0.6)))
    frame = obj.process(raw_frame(32))
    assert frame.r.mode is CorrectionMode.HOLD_M3
    assert frame.r.applied_offset == radians(0.32)
    assert frame.r.expiry_reason is FeedbackReason.EXCESS_STEP
    assert frame.r.information_approved_t == anchor


@pytest.mark.parametrize("field,value,reason", [
    ("observable", False, FeedbackReason.UNOBSERVABLE),
    ("variance", None, FeedbackReason.INVALID_VARIANCE),
    ("variance", -1, FeedbackReason.INVALID_VARIANCE),
    ("variance", float("nan"), FeedbackReason.INVALID_VARIANCE),
])
def test_phase4_covariance_and_observability_rejection_is_per_axis(initializer_config, policy, lifecycle, field, value, reason):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = obj.process(raw_frame(0))
    packet = MockM3().packet(frame, sequence=1, r=0.005, ax=0.1)
    packet = replace(packet, ax=replace(packet.ax, estimate=replace(packet.ax.estimate, **{field: value})))
    decision = obj.stage_feedback(packet)
    assert decision.r is FeedbackReason.STAGED and decision.ax is reason
    frame = obj.process(raw_frame(1))
    assert frame.r.estimate_approved and not frame.ax.estimate_approved
    assert frame.ax.corrected_value == frame.ax.raw.value


def test_phase4_seed_invalid_revocation_disables_fallback(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = calibrate(obj)
    revoke = replace(no_update(FeedbackAction.REVOKE), reason=RevocationReason.SEED_INVALID)
    packet = MockM3().packet(frame, sequence=1)
    obj.stage_feedback(replace(packet, r=revoke))
    frame = obj.process(raw_frame(30))
    assert not frame.r.estimate_approved
    assert frame.r.applied_offset == 0
    obj.reset_m3(m3_epoch=1)
    assert obj.offer_seed() is None


def test_phase4_sensor_changed_is_global_reset_barrier(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = obj.process(raw_frame(0))
    revoke = replace(no_update(FeedbackAction.REVOKE), reason=RevocationReason.SENSOR_CHANGED)
    obj.stage_feedback(replace(MockM3().packet(frame, sequence=1), ax=revoke))
    with pytest.raises(ValueError, match="sensor change"):
        obj.process(raw_frame(1))
    with pytest.raises(ValueError):
        obj.reset_m3(m3_epoch=1)
    obj.reset(session_id="run-A", sensor_epoch=1, m3_epoch=1)
    assert not obj.process(raw_frame(0, epoch=1)).r.estimate_approved


def test_phase4_initial_variance_lease_is_independent(initializer_config, policy, lifecycle):
    full = replace(lifecycle, initial_variance_growth_rate=0.1,
                   initial_variance_cap=policy.initial_yaw_variance_prior + 0.001)
    obj = wrapper(initializer_config, policy, full)
    frame = calibrate(obj)
    assert frame.r.estimate_approved
    obj.process(raw_frame(30))
    frame = obj.process(raw_frame(31))
    assert not frame.r.estimate_approved
    assert frame.r.expiry_reason is FeedbackReason.INITIAL_EXPIRED


def test_phase4_causal_prefix_and_bounded_retained_memory(initializer_config, policy, lifecycle):
    def run(count):
        obj = wrapper(initializer_config, policy, lifecycle)
        outputs = []
        for i in range(count):
            frame = obj.process(raw_frame(i))
            obj.prepare_m3_input()
            obj.stage_feedback(MockM3().packet(frame, sequence=i, r=0.005, ax=0.1, ay=0.2))
            assert len(obj._history) <= lifecycle.history_capacity
            assert len(obj._pending) <= 3 and len(obj._active) <= 3
            assert len(obj._m3_measurement_sources) <= len(EvidenceSignal)
            assert sum(len(v) for v in obj._evidence_high_water.values()) <= 3 * len(EvidenceSignal)
            if i < 80:
                outputs.append(frame)
        return outputs
    prefix = run(80)
    assert prefix == run(120)
    assert prefix == run(10000)


def test_phase4_evidence_cannot_reference_future_or_unknown_frames(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = obj.process(raw_frame(0))
    packet = MockM3().packet(frame, sequence=1, r=0.005)
    future = EvidenceRef(FrameId("run-A", 0, 1), EvidenceSignal.R, 0.01)
    packet = replace(packet, r=replace(packet.r, estimate=replace(packet.r.estimate, evidence=(future,), information_t=0.01)))
    assert obj.stage_feedback(packet).r is FeedbackReason.INVALID_INFORMATION


def test_phase4_m3_epoch_is_explicit_in_frames_and_input(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    obj.process(raw_frame(0))
    obj.reset_m3(m3_epoch=1, reason="mock restart")
    frame = obj.process(raw_frame(1))
    assert frame.m3_epoch == 1 and frame.m3_reset_reason == "mock restart"
    inputs = obj.prepare_m3_input()
    assert inputs.m3_epoch == 1 and inputs.seed_id is None
    assert obj.stage_feedback(MockM3().packet(frame, sequence=0, r=0.005)).r is FeedbackReason.STAGED


def test_phase4_seed_id_rejects_bool_epoch_and_unknown_ack(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = calibrate(obj)
    with pytest.raises(ValueError):
        SeedId(frame.frame_id, True)
    with pytest.raises(ValueError):
        obj.acknowledge_seed(SeedId(frame.frame_id, 0))  # Not offered.


def test_phase4_policy_cannot_be_hot_swapped(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    with pytest.raises(AttributeError):
        obj.lifecycle = replace(lifecycle, initial_max_age_s=100)
    with pytest.raises(AttributeError):
        obj.policy = policy


def test_phase4_unrepresentable_clock_rejected(initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    raw = raw_frame(0, start_t=1e308)
    with pytest.raises(ValueError, match="clock"):
        obj.process(raw)


@pytest.mark.parametrize("change", [
    {"max_feedback_lag_cycles": 0}, {"history_capacity": 2},
    {"initial_variance_growth_rate": -1},
])
def test_phase4_invalid_lifecycle_configuration(lifecycle, change):
    with pytest.raises(ValueError):
        replace(lifecycle, **change)


def test_phase4_recovery_after_expiry_requires_confirmations_again(initializer_config, policy, lifecycle):
    full = replace(lifecycle, r=replace(lifecycle.r, handover_confirmations=2, max_hold_s=0.015))
    obj = wrapper(initializer_config, policy, full)
    frame = obj.process(raw_frame(0))
    obj.stage_feedback(MockM3().packet(frame, sequence=0, r=0.005))
    frame = obj.process(raw_frame(1))
    obj.stage_feedback(MockM3().packet(frame, sequence=1, r=0.005))
    frame = obj.process(raw_frame(2))
    assert frame.r.mode is CorrectionMode.M3
    frame = obj.process(raw_frame(3))
    obj.stage_feedback(MockM3().packet(frame, sequence=3, r=0.005))
    frame = obj.process(raw_frame(4))
    assert not frame.r.estimate_approved
    assert frame.r.expiry_reason is FeedbackReason.CONFIRMING
    obj.stage_feedback(MockM3().packet(frame, sequence=4, r=0.005))
    assert obj.process(raw_frame(5)).r.mode is CorrectionMode.M3
