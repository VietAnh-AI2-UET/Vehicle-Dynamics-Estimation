"""Provisional M10 indication of sustained driver opposition to an applied LKA overlay."""
from collections import deque
from dataclasses import dataclass
from math import copysign, isfinite, isclose


@dataclass(frozen=True)
class OverrideThresholds:
    driver_enter_nm: float = 2.0
    driver_exit_nm: float = 1.0
    overlay_enter_nm: float = .6
    overlay_exit_nm: float = .3
    enter_s: float = .12
    exit_s: float = .15
    bridge_s: float = 1.0

    def __post_init__(self):
        for low, high in ((self.driver_exit_nm, self.driver_enter_nm),
                          (self.overlay_exit_nm, self.overlay_enter_nm)):
            if not 0 < low < high or not isfinite(high):
                raise ValueError("override torque thresholds must be finite, positive and ordered")
        if not all(isfinite(t) and t > 0 for t in (self.enter_s, self.exit_s, self.bridge_s)):
            raise ValueError("override confirmation times must be finite and positive")
        if self.bridge_s < self.exit_s:
            raise ValueError("override bridge must cover the normal release time")


class DriverOverrideDetector:
    """One sample per 10 ms. None means the required observations are unavailable."""

    def __init__(self, thresholds=OverrideThresholds()):
        self.thresholds = thresholds
        self.last_t = None
        self._torques = deque(maxlen=7)  # Current and 60 ms earlier at 100 Hz.
        self._clear()

    def _clear(self):
        self.active = False
        self.direction = 0
        self.since = None
        self._torques.clear()
        self._previous_drop = False

    def _maintain(self, t, hands_on, driver_nm, overlay_nm):
        limits = self.thresholds
        driver = self.direction * driver_nm
        opposition = -self.direction * overlay_nm
        self._torques.append(driver)
        # Two consecutive 60 ms drops qualify a rapid unloading of the wheel.
        dropping = len(self._torques) == 7 and self._torques[0] - driver >= 3.0
        released = dropping and self._previous_drop and driver <= limits.driver_exit_nm
        self._previous_drop = dropping
        strong_overlay = opposition >= 2.0
        holding_torque = limits.driver_exit_nm * (.5 if strong_overlay else 1.0)
        if released:
            self._clear()
        elif hands_on and driver >= holding_torque and opposition >= limits.overlay_exit_nm:
            self.since = None
        elif self.since is None:
            self.since = t
        else:
            # Bridge a temporary lull only while LKA still resists in the original direction.
            timeout = limits.bridge_s if strong_overlay and driver > -limits.driver_enter_nm else limits.exit_s
            if t - self.since >= timeout - 1e-9:
                self._clear()

    def step(self, t, hands_on, driver_nm, overlay_nm):
        if t is None or not isfinite(t) or (self.last_t is not None and t <= self.last_t):
            self._clear()
            return None
        contiguous = self.last_t is None or isclose(t-self.last_t, .01, rel_tol=0., abs_tol=1e-8)
        self.last_t = t
        if (not contiguous or hands_on is None or driver_nm is None or overlay_nm is None
                or not isfinite(driver_nm) or not isfinite(overlay_nm)):
            self._clear()
            return None
        if overlay_nm == 0.:
            self._clear()
            return False

        direction = copysign(1, driver_nm)
        opposed = driver_nm * overlay_nm < 0
        limits = self.thresholds
        if self.active:
            self._maintain(t, hands_on, driver_nm, overlay_nm)
        elif hands_on and opposed and abs(driver_nm) >= limits.driver_enter_nm and abs(overlay_nm) >= limits.overlay_enter_nm:
            if self.since is None or self.direction != direction:
                self.since, self.direction = t, direction
            confirmed = abs(driver_nm) >= 1.3 * limits.driver_enter_nm or abs(overlay_nm) >= 1.5
            if confirmed and t-self.since >= limits.enter_s-1e-9:
                self.active, self.since = True, None
                self._torques.append(abs(driver_nm))
        else:
            self._clear()
        return self.active
