"""M9 handwheel balance, input timing and hands-on dwell at 100 Hz."""

from dataclasses import replace
from math import exp, pi

import pytest

from benchmarks.member_a_adapter import handwheel_frame
from vde.driver_torque import HandwheelCalibration, HandwheelTorqueEstimator, TorqueReason


def _estimator(actor="simulated_driver"):
    return HandwheelTorqueEstimator(HandwheelCalibration(.03, .05, .1, "test calibration"), driver_actor=actor)


def _frame(k, torque=0., speed=0.):
    return handwheel_frame({"Steering torque": str(torque), "Steering wheel angle": "-90",
                            "Steering wheel speed": str(speed)}, k / 100, "test-clock")


@pytest.mark.parametrize("sign", (-1, 1))
def test_handwheel_uses_si_and_signed_wheel_balance(sign):
    estimator = _estimator("human")
    first = estimator.step(_frame(0))
    assert first.reason is TorqueReason.WARMING_UP and first.hands_on is None
    frame = _frame(1, sign * .3, sign * 180)
    assert frame.theta_sw.signal.value == pytest.approx(-pi / 2)
    assert frame.omega_sw.signal.value == pytest.approx(sign * pi)
    assert frame.omega_sw.signal.source_t == frame.t == .01
    omega = pi * (1 - exp(-2 * pi * 30 * .01))
    result = estimator.step(frame)
    assert result.driver_torque_nm == pytest.approx(sign * (.3 + .03 * omega / .01 + .05 * omega + .1))


def test_short_large_impulse_and_sign_reversal_cannot_complete_dwell():
    estimator = _estimator()
    torque = [0.] * 5 + [20.] * 8 + [0.] * 15 + [2.] * 12 + [-2.] * 12
    results = [estimator.step(_frame(k, value)) for k, value in enumerate(torque)]
    assert all(result.hands_on is not True for result in results)
    end = len(torque)
    confirm = [estimator.step(_frame(k, -2.)) for k in range(end, end + 12)]
    assert confirm[-1].hands_on is True
    band = [estimator.step(_frame(k, -.35)) for k in range(end + 12, end + 30)]
    assert all(result.hands_on is True for result in band)
    release = [estimator.step(_frame(k)) for k in range(end + 30, end + 45)]
    assert release[-1].hands_on is False


def test_entry_dwell_takes_at_least_150ms_and_resets_on_dropout():
    estimator = _estimator()
    sequence = [estimator.step(_frame(k, 1.)) for k in range(17)]
    assert all(result.hands_on is None for result in sequence[:-1])
    assert sequence[-1].t - sequence[1].t == pytest.approx(.15)
    assert sequence[-1].hands_on is True
    gap = estimator.step(replace(_frame(17), omega_sw=None))
    assert gap.reason is TorqueReason.MISSING_INPUT and gap.hands_on is None
    resume = estimator.step(_frame(18, 1., 180.))
    assert resume.reason is TorqueReason.WARMING_UP and resume.driver_torque_nm is None
    next_sample = estimator.step(_frame(19, 1., 180.))
    assert next_sample.driver_torque_nm == pytest.approx(1. + .05 * pi + .1)
    assert next_sample.hands_on is None
    assert estimator.step(_frame(23, 1., -180.)).reason is TorqueReason.WARMING_UP
    assert estimator.step(_frame(24, 0., -180.)).driver_torque_nm == pytest.approx(-.05 * pi - .1)


@pytest.mark.parametrize("sign", (-1, 1))
def test_steady_torque_then_gradual_unloading_releases_earlier_in_simulation(sign):
    torques = [1.65] * 65 + [1.65 * exp(-k * .01 / .13) for k in range(50)]
    simulator = _estimator()
    reference = _estimator("human")
    replay = lambda estimator: [
        estimator.step(_frame(k, sign * torque)) for k, torque in enumerate(torques)
    ]
    improved, baseline = replay(simulator), replay(reference)
    assert [r.driver_torque_nm for r in improved] == [r.driver_torque_nm for r in baseline]
    assert all(r.hands_on is True for r in improved[16:65])
    first_off = lambda results: next(r.t for r in results[65:] if r.hands_on is False)
    assert first_off(improved) < first_off(baseline)


def test_near_exit_torque_plateau_and_sign_reversal_match_threshold_classifier():
    torques = [1.65] * 65 + [.36] * 30 + [1.65] * 40 + [-1.65] * 40 + [-.36] * 30
    simulator, reference = _estimator(), _estimator("human")
    for k, torque in enumerate(torques):
        frame = _frame(k, torque)
        assert simulator.step(frame).hands_on == reference.step(frame).hands_on


def test_incompatible_units_timestamps_and_unqualified_actor_stay_unknown():
    estimator = _estimator()
    frame = _frame(1)
    speed = frame.omega_sw
    wrong_units = replace(speed, declaration=replace(speed.declaration, unit="deg/s"))
    stale = replace(speed, signal=replace(speed.signal, source_t=0.))
    future = replace(speed, signal=replace(speed.signal, source_t=.03))
    results = (
        estimator.step(replace(frame, omega_sw=wrong_units)),
        estimator.step(replace(frame, t=.02, omega_sw=stale)),
        _estimator().step(replace(frame, omega_sw=future)),
        _estimator("robot").step(frame),
    )
    assert [result.reason for result in results] == [
        TorqueReason.INCOMPATIBLE_INPUT, TorqueReason.STALE_INPUT,
        TorqueReason.FUTURE_SAMPLE, TorqueReason.DRIVER_ACTOR_UNQUALIFIED,
    ]
    assert all(not result.valid and result.hands_on is None for result in results)
