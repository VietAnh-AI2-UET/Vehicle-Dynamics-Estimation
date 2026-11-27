from math import nan

import numpy as np
import pytest

from vde.driver_override import DriverOverrideDetector, OverrideThresholds


@pytest.mark.parametrize("sign", [-1, 1])
def test_override_requires_same_direction_of_opposition_for_full_dwell(sign):
    detector = DriverOverrideDetector()
    for k in range(50):
        assert detector.step(k/100, True, 4*sign, .9*sign) is False
    for k in range(50, 60):
        assert detector.step(k/100, True, -4*sign, .9*sign) is False
    for k in range(60, 72):
        assert detector.step(k/100, True, 4*sign, -.9*sign) is False
    assert detector.step(.72, True, 4*sign, -.9*sign) is True
    assert detector.step(.73, True, 1.2*sign, -.4*sign) is True
    for k in range(74, 89):
        assert detector.step(k/100, True, .5*sign, -.4*sign) is True
    assert detector.step(.89, True, .5*sign, -.4*sign) is False


def test_bounded_bridge_and_rapid_release():
    detector = DriverOverrideDetector()
    for k in range(25):
        active = detector.step(k/100, True, 2.8, -3.)
    assert active
    for k in range(25, 125):
        assert detector.step(k/100, False, .4, -3.)
    assert detector.step(1.25, False, .4, -3.) is False
    for k in range(126, 151):
        active = detector.step(k/100, True, 4., -3.)
    assert active
    assert detector.step(1.51, True, .5, -3.)
    assert detector.step(1.52, True, .5, -3.) is False


def test_marginal_opposition_cannot_enter_on_duration_alone():
    detector = DriverOverrideDetector()
    for k in range(60):
        assert detector.step(k/100, True, 2.1, -.9) is False


@pytest.mark.parametrize("contact,torque,overlay", [(None,4.,-2.),(True,None,-2.),(True,4.,None),(True,4.,nan)])
def test_missing_inputs_reset_history(contact,torque,overlay):
    detector = DriverOverrideDetector()
    for t in np.arange(23)/100:
        result = detector.step(t,True,4.,-2.)
    assert result is True
    assert detector.step(.23,contact,torque,overlay) is None
    assert detector.step(.24,True,4.,-2.) is False
    assert detector.step(.35,True,4.,-2.) is None
    assert detector.step(.36,True,4.,0.) is False


def test_hands_off_never_qualifies_and_invalid_policy_is_rejected():
    detector = DriverOverrideDetector()
    assert all(detector.step(k/100, False, 4., -2.) is False for k in range(60))
    with pytest.raises(ValueError):
        OverrideThresholds(driver_exit_nm=3.)
