"""Synthetic validation only; all parameters/limits here are test settings.

Truth stays in this test module. The independent plant uses 1 ms midpoint
integration rather than the estimator's 10 ms RK4 and Jacobian routines.
"""

from dataclasses import fields, replace
from math import atan2, radians, sin

import numpy as np
import pytest

from tests.test_bias_feedback_contract import initializer_config, policy, raw_frame
from tests.test_bias_feedback_lifecycle import lifecycle, wrapper, calibrate
from vde.bias_feedback import (
    AxisLifecyclePolicy, BiasFeedbackIntegrator, CorrectionMode, EvidenceRef, EvidenceSignal,
    FeedbackLifecyclePolicy,
    FeedbackAction, FrameId, M3BiasInput,
)
from vde.bias_removal import Signal
from vde.state_estimator import (
    EKFConfig, EKFHealth, EKFInput, ModelAssumptions, NominalVehicleParameters,
    VehicleStateEKF, bicycle_step,
)


@pytest.fixture
def nominal():
    return NominalVehicleParameters(1650., 2700., 1.2, 1.5, 80000., 95000., 16.)


@pytest.fixture
def assumptions():
    return ModelAssumptions(True, True, True, True, True)


@pytest.fixture
def config():
    return EKFConfig(
        coordinate_contract="test-specific-force-v1", period_s=.01,
        timestamp_tolerance_s=1e-9, control_max_age_s=.025,
        yaw_max_delay_s=0., information_max_age_s=.05,
        min_speed_mps=3., max_speed_mps=35., max_road_steer_rad=.10,
        max_tire_slip_rad=.12, max_sideslip_rad=.12, max_lateral_accel_mps2=4.,
        initial_state=(0., 0., 0.),
        initial_covariance=((.25, 0., 0.), (0., .01, 0.), (0., 0., radians(.5)**2)),
        process_spectral_density=(.0025, 1e-6, 1e-10), yaw_variance=1e-8,
        innovation_nis_limit=25., min_yaw_updates=30, min_information_span_s=.29,
        variance_caps=(.1, .001, radians(.1)**2), max_abs_yaw_bias_radps=radians(1.),
        observability_scales=(1., .1, .01), observability_min_singular=1e-7,
        covariance_tolerance=1e-12,
    )


def estimator(nominal, config, assumptions, **kwargs):
    return VehicleStateEKF(nominal, config, assumptions,
                           session_id="run-A", sensor_epoch=0, m3_epoch=0, **kwargs)


def open_loop(initializer_config, policy):
    axis = AxisLifecyclePolicy(.10, .10, .03, 1e-10, 1e-9, 1., 1)
    life = FeedbackLifecyclePolicy(axis, axis, axis, .20, .001, 1e-9, 5, 8)
    return BiasFeedbackIntegrator(initializer_config, policy, session_id="run-A",
                                  sensor_epoch=0, m3_epoch=0, lifecycle=life)


def integrate_plant(x, speed, delta, p):
    def derivative(state):
        vy, r = state
        ff = p.cf_n_per_rad * (delta - atan2(vy + p.lf_m * r, speed))
        fr = -p.cr_n_per_rad * atan2(vy - p.lr_m * r, speed)
        return np.array([(ff + fr) / p.mass_kg - speed * r,
                         (p.lf_m * ff - p.lr_m * fr) / p.inertia_kgm2])
    for _ in range(10):
        x = x + .001 * derivative(x + .0005 * derivative(x))
    return x


def issue(obj, i, yaw, *, speed=15., delta=0., valid=True, source_t=None):
    raw = raw_frame(i, yaw, moving=True, source_t=source_t)
    raw = replace(raw, ego=replace(raw.ego, v=replace(raw.ego.v, value=speed),
                  r=replace(raw.ego.r, valid=valid),
                  wheels=tuple(replace(w, value=speed) for w in raw.ego.wheels)))
    obj.process(raw)
    inp = obj.prepare_m3_input()
    return EKFInput(inp, Signal(speed, True, raw.t), Signal(delta * 16, True, raw.t))


def scenario(nominal, config, assumptions, initializer_config, policy, *,
             count=600, bias=radians(.3), steering=lambda t: 0., seed=71, noise=1e-4):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    rng = np.random.default_rng(seed)
    x = np.zeros(2)
    results, truths, inputs = [], [], []
    for i in range(count):
        if i:
            x = integrate_plant(x, 15., steering((i-1)*.01), nominal)
        inp = issue(obj, i, float(x[1] + bias + rng.normal(0, noise)), delta=steering(i*.01))
        inputs.append(inp)
        results.append(ekf.update(inp))
        truths.append(x.copy())
    return results, np.array(truths), inputs, ekf


@pytest.mark.parametrize("bias", [0., radians(.3), -radians(.3)])
def test_straight_and_total_bias(nominal, config, assumptions, initializer_config, policy, bias):
    results, truth, _, _ = scenario(nominal, config, assumptions, initializer_config, policy, bias=bias)
    result = results[-1]
    assert result.health is EKFHealth.TRACKING
    assert result.lateral_valid and result.yaw_bias_valid
    assert abs(result.vy_mps) < .01
    assert abs(result.total_yaw_bias_radps - bias) < radians(.1)
    assert abs(result.sideslip_rad) < radians(.1)
    assert result.feedback.r.action is FeedbackAction.ESTIMATE
    assert result.feedback.ax.action is FeedbackAction.REVOKE
    assert result.ax_bias is result.ay_bias is result.bank_rad is result.grade_rad is None
    assert not any((result.ax_bias_valid, result.ay_bias_valid, result.bank_valid, result.grade_valid))


@pytest.mark.parametrize("steering", [lambda t: .015, lambda t: .018 * sin(1.4*t),
                                     lambda t: .02 if t >= 1. else 0.])
def test_turn_and_transient_sideslip(nominal, config, assumptions, initializer_config, policy, steering):
    results, truths, _, _ = scenario(nominal, config, assumptions, initializer_config, policy,
                                     steering=steering, count=800)
    selected = [(r, x) for r, x in zip(results[200:], truths[200:]) if r.lateral_valid]
    assert len(selected) == 600
    vy_error = np.array([r.vy_mps-x[0] for r, x in selected])
    beta_error = np.array([r.sideslip_rad-atan2(x[0], 15.) for r, x in selected])
    assert np.sqrt(np.mean(vy_error**2)) < .02
    assert np.sqrt(np.mean(beta_error**2)) < radians(.3)
    assert abs(results[-1].total_yaw_bias_radps-radians(.3)) < radians(.1)


def test_discrete_jacobian_matches_finite_difference(nominal):
    x = np.array([.16, .12, .004])
    _, jac = bicycle_step(x, 15., .02, .01, nominal)
    numeric = np.empty((3, 3))
    for i in range(3):
        step = np.zeros(3)
        step[i] = 1e-6
        plus, _ = bicycle_step(x+step, 15., .02, .01, nominal)
        minus, _ = bicycle_step(x-step, 15., .02, .01, nominal)
        numeric[:, i] = (plus-minus)/2e-6
    np.testing.assert_allclose(jac, numeric, rtol=1e-7, atol=1e-10)


@pytest.mark.parametrize("speed", [0., .1, 2.99, -5., 36.])
def test_unsupported_speed_no_singularity(nominal, config, assumptions, initializer_config, policy, speed):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    for i in range(80):
        result = ekf.update(issue(obj, i, .004, speed=speed))
        assert np.isfinite(result.state).all()
        assert not result.lateral_valid and not result.yaw_bias_valid
        assert not result.yaw_update_used
    assert result.health in (EKFHealth.LOW_SPEED, EKFHealth.UNSUPPORTED)


def test_covariance_finite_symmetric_positive(nominal, config, assumptions, initializer_config, policy):
    results, _, _, _ = scenario(nominal, config, assumptions, initializer_config, policy,
                                 count=1000, steering=lambda t: .02*sin(t))
    for result in results:
        p = np.array(result.covariance)
        assert np.isfinite(result.state).all()
        np.testing.assert_allclose(p, p.T, atol=1e-14)
        assert np.linalg.eigvalsh(p)[0] > 0
        if result.sideslip_variance is not None:
            assert result.sideslip_variance > 0


def test_one_update_nis_and_nees_consistency(nominal, config, assumptions, initializer_config, policy):
    # A controlled covariance check, not a claim of real-log coverage. The
    # first-step observation is exactly linear in r/b; the prior is known.
    p0 = np.diag([1e-4, 1e-6, 1e-7])
    c = replace(config, initial_covariance=tuple(tuple(row) for row in p0))
    rng = np.random.default_rng(20261110)
    nis, nees = [], []
    for _ in range(1000):
        truth = rng.multivariate_normal(np.zeros(3), p0)
        observed = float(truth[1]+truth[2]+rng.normal(0., np.sqrt(c.yaw_variance)))
        obj = open_loop(initializer_config, policy)
        ekf = estimator(nominal, c, assumptions)
        result = ekf.update(issue(obj, 0, observed))
        assert result.yaw_update_used
        error = np.array(result.state)-truth
        covariance = np.array(result.covariance)
        nis.append(result.nis)
        nees.append(float(error @ np.linalg.solve(covariance, error)))
        h = np.array([0., 1., 1.])
        assert h @ covariance @ h < h @ p0 @ h
    assert .85 < np.mean(nis) < 1.15  # Expected 1 DOF under this known model.
    assert 2.7 < np.mean(nees) < 3.3  # Expected 3 DOF, includes cross-covariance.


def test_dropout_expires_and_recovers(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    for i in range(200):
        result = ekf.update(issue(obj, i, .005))
    assert result.yaw_bias_valid
    prior = np.array(result.covariance)
    result = ekf.update(issue(obj, 200, .005, valid=False))
    assert result.health is EKFHealth.PREDICT_ONLY
    assert result.feedback.r.action is FeedbackAction.NO_UPDATE
    for i in range(201, 220):
        result = ekf.update(issue(obj, i, .005, valid=False))
    assert not result.yaw_bias_valid and not result.lateral_valid
    assert np.array(result.covariance)[2, 2] > prior[2, 2]
    for i in range(220, 260):
        result = ekf.update(issue(obj, i, .005))
    assert result.yaw_bias_valid


def test_control_dropout_requalifies(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    for i in range(100):
        result = ekf.update(issue(obj, i, .005))
    assert result.lateral_valid
    inp = issue(obj, 100, .005)
    result = ekf.update(replace(inp, steering_wheel_angle=None))
    assert not result.lateral_valid and result.yaw_update_count == 0
    result = ekf.update(issue(obj, 101, .005))
    assert not result.lateral_valid and result.yaw_update_count == 1
    for i in range(102, 140):
        result = ekf.update(issue(obj, i, .005))
    assert result.lateral_valid


@pytest.mark.parametrize("field", [f.name for f in fields(ModelAssumptions)])
def test_unconfirmed_assumptions_fail_closed(nominal, config, assumptions, initializer_config, policy, field):
    results, _, _, _ = scenario(nominal, config, replace(assumptions, **{field: False}),
                                 initializer_config, policy, count=50)
    assert all(r.health is EKFHealth.UNSUPPORTED and not r.yaw_bias_valid for r in results)


def test_local_unobservable_nominal_rejects(nominal, config, assumptions, initializer_config, policy):
    # At zero state, lf*Cf == lr*Cr removes vy-to-yaw coupling.
    p = replace(nominal, cr_n_per_rad=nominal.cf_n_per_rad*nominal.lf_m/nominal.lr_m)
    results, _, _, _ = scenario(p, config, assumptions, initializer_config, policy, count=50, bias=0., noise=0.)
    assert all(not r.yaw_bias_valid for r in results)
    assert results[-1].reason == "local_observability_deficient"


def test_corrected_measurement_offset_equivalence(nominal, config, assumptions, initializer_config, policy):
    _, _, inputs, _ = scenario(nominal, config, assumptions, initializer_config, policy, count=180)
    raw_filter = estimator(nominal, config, assumptions)
    corrected_filter = estimator(nominal, config, assumptions)
    for inp in inputs:
        frame = inp.bias_input.measurements
        offset = radians(.3) if frame.frame_id.cycle_id % 2 else radians(-.2)
        corrected = replace(frame, r=replace(frame.r, applied_offset=offset,
                                             corrected_value=frame.r.raw.value-offset))
        other = replace(inp, bias_input=replace(inp.bias_input, measurements=corrected))
        a, b = raw_filter.update(inp), corrected_filter.update(other)
        np.testing.assert_allclose(a.state, b.state, rtol=0, atol=2e-16)
        np.testing.assert_allclose(a.covariance, b.covariance, rtol=0, atol=2e-16)
        if a.innovation is not None:
            assert a.innovation == pytest.approx(b.innovation, abs=2e-16)


def test_50hz_and_duplicate_grants(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    count = 0
    for i in range(100):
        source = round((i//2)*.02, 8)
        inp = issue(obj, i, .005, source_t=source)
        # Even a malformed repeated grant cannot spend the source twice.
        if i % 2:
            ref = EvidenceRef(inp.bias_input.measurements.frame_id, EvidenceSignal.R, source)
            inp = replace(inp, bias_input=replace(inp.bias_input, update_sources=(ref,)))
        result = ekf.update(inp)
        count += result.yaw_update_used
    assert count == 50 and result.yaw_update_count == 50
    assert result.information_t == .98


def test_no_grant_no_correction(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    inp = issue(obj, 0, .005)
    result = ekf.update(replace(inp, bias_input=replace(inp.bias_input, update_sources=())))
    assert not result.yaw_update_used and result.yaw_update_count == 0


def test_seed_handoff_and_real_feedback(nominal, config, assumptions, initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    seed = obj.offer_seed()
    assert seed is not None
    ekf = estimator(nominal, config, assumptions, seed=seed)
    obj.acknowledge_seed(seed.seed_id)
    bootstrap = EKFInput(obj.prepare_m3_input(), Signal(0., True, .29), Signal(0., True, .29))
    result = ekf.update(bootstrap)
    assert result.yaw_update_count == 0
    assert result.state[2] == seed.r.value
    accepted = False
    previous = None
    for i in range(30, 240):
        inp = issue(obj, i, radians(.32))
        result = ekf.update(inp)
        decision = obj.stage_feedback(result.feedback)
        assert decision.header_accepted
        if result.feedback.r.action is FeedbackAction.ESTIMATE:
            assert result.feedback.r.estimate.information_t > seed.r_last_source_t
            assert inp.bias_input.measurements.r.applied_offset != result.total_yaw_bias_radps
            accepted = True
        if previous is not None and previous.feedback.r.action is FeedbackAction.ESTIMATE:
            current = inp.bias_input.measurements.r
            assert current.mode is CorrectionMode.M3
            assert current.applied_offset == previous.total_yaw_bias_radps
            assert current.corrected_value == current.raw.value-current.applied_offset
        previous = result
    assert accepted
    assert abs(result.total_yaw_bias_radps-radians(.32)) < radians(.01)


def test_seed_cannot_spend_calibration_evidence(nominal, config, assumptions, initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    frame = calibrate(obj)
    seed = obj.offer_seed()
    ekf = estimator(nominal, config, assumptions, seed=seed)
    ref = EvidenceRef(frame.frame_id, EvidenceSignal.R, frame.r.raw.source_t)
    grant = M3BiasInput(frame, 0, seed.seed_id, (ref,), True)
    result = ekf.update(EKFInput(grant, Signal(15., True, frame.t), Signal(0., True, frame.t)))
    assert result.yaw_update_count == 0


@pytest.mark.parametrize("mutation", ["session", "sensor", "m3", "time", "cycle", "offset", "seed"])
def test_protocol_requires_coordinated_reset(nominal, config, assumptions, initializer_config, policy, mutation):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    ekf.update(issue(obj, 0, .005))
    inp = issue(obj, 1, .005)
    frame = inp.bias_input.measurements
    if mutation == "session":
        frame = replace(frame, frame_id=replace(frame.frame_id, session_id="other"))
    elif mutation == "sensor":
        frame = replace(frame, frame_id=replace(frame.frame_id, sensor_epoch=1))
    elif mutation == "m3":
        frame = replace(frame, m3_epoch=1)
    elif mutation == "time":
        frame = replace(frame, t=.02)
    elif mutation == "cycle":
        frame = replace(frame, frame_id=replace(frame.frame_id, cycle_id=0))
    elif mutation == "offset":
        frame = replace(frame, r=replace(frame.r, applied_offset=.1))
    else:
        inp = replace(inp, bias_input=replace(inp.bias_input, seed_id=object()))
    inp = replace(inp, bias_input=replace(inp.bias_input, measurements=frame))
    with pytest.raises(ValueError):
        ekf.update(inp)


def test_causal_prefix_and_bounded_state(nominal, config, assumptions, initializer_config, policy):
    results, _, inputs, original = scenario(nominal, config, assumptions, initializer_config, policy, count=500)
    replay = estimator(nominal, config, assumptions)
    for inp, expected in zip(inputs[:100], results[:100]):
        assert replay.update(inp) == expected
    assert set(original.__dict__) == set(replay.__dict__)
    assert original._x.shape == (3,) and original._p.shape == (3, 3)
    assert len(original._controls) == 2
    assert not any(isinstance(value, list) for value in original.__dict__.values())
    # Extend with a different future; the already issued frozen records persist.
    old = results[99]
    for inp in inputs[100:]:
        frame = inp.bias_input.measurements
        r = replace(frame.r, corrected_value=.4, raw=replace(frame.r.raw, value=.4))
        replay.update(replace(inp, bias_input=replace(inp.bias_input, measurements=replace(frame, r=r))))
    assert results[99] == old


def test_runtime_records_have_no_truth_fields():
    for cls in (EKFInput, M3BiasInput, NominalVehicleParameters):
        assert not any("truth" in f.name or "reference" in f.name or "gt" in f.name for f in fields(cls))


@pytest.mark.parametrize("change", [dict(mass_kg=0), dict(cf_n_per_rad=float("nan")), dict(steering_ratio=-1)])
def test_nominal_parameters_required(nominal, change):
    with pytest.raises(ValueError):
        replace(nominal, **change)


@pytest.mark.parametrize("change", [dict(min_speed_mps=0), dict(yaw_variance=0),
                                  dict(process_spectral_density=(0., 0., 0.)),
                                  dict(initial_covariance=((1., 2., 0.), (2., 1., 0.), (0., 0., 1.)))])
def test_invalid_configuration(config, change):
    with pytest.raises(ValueError):
        replace(config, **change)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), -float("inf")])
def test_invalid_yaw_never_assimilated(nominal, config, assumptions, initializer_config, policy, bad):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    result = ekf.update(issue(obj, 0, bad))
    assert not result.yaw_update_used and not result.yaw_bias_valid
    assert np.isfinite(result.state).all()


@pytest.mark.parametrize("control", ["longitudinal_speed", "steering_wheel_angle"])
def test_stale_and_changed_held_controls(nominal, config, assumptions, initializer_config, policy, control):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    inp = issue(obj, 0, .005)
    ekf.update(inp)
    inp = issue(obj, 1, .005)
    old = getattr(inp, control)
    result = ekf.update(replace(inp, **{control: replace(old, source_t=-.1)}))
    assert not result.lateral_valid and "stale" in result.reason
    inp = issue(obj, 2, .005)
    result = ekf.update(replace(inp, **{control: replace(old, source_t=0., value=1.)}))
    assert not result.lateral_valid and "source_discontinuity" in result.reason


def test_delayed_yaw_not_treated_as_current(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    inp = issue(obj, 0, .005, source_t=-.01)
    result = ekf.update(inp)
    assert not result.yaw_update_used
    assert result.yaw_update_count == 0


def test_gyro_spike_gated_and_no_reuse(nominal, config, assumptions, initializer_config, policy):
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    for i in range(200):
        ekf.update(issue(obj, i, .005))
    result = ekf.update(issue(obj, 200, 1.))
    assert not result.yaw_update_used
    assert result.reason == "yaw_innovation_rejected"
    assert result.feedback.r.action is FeedbackAction.NO_UPDATE
    recovered = ekf.update(issue(obj, 201, .005))
    assert recovered.yaw_update_used and recovered.yaw_bias_valid


def test_numeric_backend_failure_latches_until_new_instance(nominal, config, assumptions,
                                                          initializer_config, policy, monkeypatch):
    import vde.state_estimator as module
    obj = open_loop(initializer_config, policy)
    ekf = estimator(nominal, config, assumptions)
    previous = ekf.update(issue(obj, 0, .005))
    def fail(*args):
        raise np.linalg.LinAlgError("injected numerical failure")
    with monkeypatch.context() as context:
        context.setattr(module, "bicycle_step", fail)
        result = ekf.update(issue(obj, 1, .005))
    assert result.health is EKFHealth.NUMERICAL_FAILURE
    assert result.state == previous.state and result.covariance == previous.covariance
    result = ekf.update(issue(obj, 2, .005))
    assert result.health is EKFHealth.NUMERICAL_FAILURE and not result.yaw_update_used
    assert result.reason == "numerical_failure_reset_required"


def test_m3_reset_needs_new_instance_and_isolates_seed(nominal, config, assumptions,
                                                     initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    seed = obj.offer_seed()
    old = estimator(nominal, config, assumptions, seed=seed)
    obj.acknowledge_seed(seed.seed_id)
    old.update(EKFInput(obj.prepare_m3_input(), Signal(0., True, .29), Signal(0., True, .29)))
    obj.reset_m3(m3_epoch=1)
    inp = issue(obj, 30, .005)
    with pytest.raises(ValueError):
        old.update(inp)
    with pytest.raises(ValueError):
        VehicleStateEKF(nominal, config, assumptions, session_id="run-A",
                        sensor_epoch=0, m3_epoch=1, seed=seed)
    new = VehicleStateEKF(nominal, config, assumptions, session_id="run-A", sensor_epoch=0, m3_epoch=1)
    result = new.update(inp)
    assert result.yaw_update_count == 1 and not result.yaw_bias_valid


def test_incompatible_seed_cross_covariance_rejected(nominal, config, assumptions,
                                                   initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    seed = obj.offer_seed()
    # This prior is SPD before replacing Pbb with the much smaller seed variance.
    covariance = ((.25, 0., .001), (0., .01, 0.), (.001, 0., radians(.5)**2))
    bad_joint_prior = replace(config, initial_covariance=covariance)
    with pytest.raises(ValueError, match="covariance"):
        estimator(nominal, bad_joint_prior, assumptions, seed=seed)


def test_delayed_seed_offer_uses_state_time_not_calibration_frame(nominal, config, assumptions,
                                                               initializer_config, policy, lifecycle):
    obj = wrapper(initializer_config, policy, lifecycle)
    calibrate(obj)
    for i in range(30, 36):
        obj.process(raw_frame(i))
    seed = obj.offer_seed()
    assert seed.through_frame.cycle_id == 29 and seed.state_t == .35
    ekf = estimator(nominal, config, assumptions, seed=seed)
    obj.acknowledge_seed(seed.seed_id)
    inp = EKFInput(obj.prepare_m3_input(), Signal(15., True, .35), Signal(0., True, .35))
    result = ekf.update(inp)
    assert result.yaw_update_used and result.yaw_update_count == 1
    assert result.information_t == .35


def test_inputs_excluded_accelerometers_do_not_change_state(nominal, config, assumptions,
                                                          initializer_config, policy):
    _, _, inputs, _ = scenario(nominal, config, assumptions, initializer_config, policy, count=120)
    a = estimator(nominal, config, assumptions)
    b = estimator(nominal, config, assumptions)
    for inp in inputs:
        frame = inp.bias_input.measurements
        # Gravity-like ax/ay offsets or invalid acceleration do not enter this subset.
        ay = replace(frame.ay, raw=Signal(.513, True, frame.t), corrected_value=.513)
        ax = replace(frame.ax, raw=Signal(None, False, frame.t), corrected_value=None, sample_valid=False)
        changed = replace(inp, bias_input=replace(inp.bias_input, measurements=replace(frame, ax=ax, ay=ay)))
        assert a.update(inp) == b.update(changed)
