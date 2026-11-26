"""Causal yaw derivative and M6 target alignment; no simulator/scoring access.

Timing/jump limits retain the experimental 5A baseline and are not calibrated
production values. No interpolation or reuse of held observations is allowed.
"""

from dataclasses import dataclass
from .bias_feedback import CorrectionMode
from .bias_removal import Signal, _finite_number
from .parameter_rls import RegressionObservation

DT = .01


@dataclass(frozen=True)
class DerivativeResult:
    signal: Signal | None
    reason: str
    support: tuple[float, float] | None = None
    offset_delta: float | None = None
    offset_slew_radps2: float | None = None


class CorrectedYawDerivative:
    """Causal backward difference over distinct original gyro observations.

    Same-authority offset changes remain in d(r_corr)/dt and are diagnosed.
    Authority changes or offset steps > 0.001 rad/s discard the crossing pair.
    Max support interval 0.025 s; latest sample age <= 0.03 s. Experimental.
    """

    def __init__(self):
        self.reset()

    def reset(self):
        self._last = self._frame = None

    def update(self, frame, mode):
        identity = (frame.frame_id.session_id, frame.frame_id.sensor_epoch, frame.m3_epoch)
        stamp = (identity, frame.frame_id.cycle_id, frame.t)
        discontinuity = self._frame is not None and (identity != self._frame[0]
            or frame.frame_id.cycle_id != self._frame[1]+1 or abs(frame.t-self._frame[2]-DT) > 1e-9)
        self._frame = stamp
        if discontinuity:
            self._last = None
        item = frame.r_corr
        signal = item.signal if item else None
        correction = item.correction if item else None
        if (signal is None or correction is None or correction.approved is not True or signal.valid is not True
                or not _finite_number(signal.value) or not _finite_number(signal.source_t)
                or not _finite_number(correction.offset) or not _finite_number(correction.information_t)
                or not 0 <= frame.t-signal.source_t <= .03 or not 0 <= frame.t-correction.information_t <= .2):
            self._last = None
            return DerivativeResult(None, "correction_or_sample_unavailable")
        authority = ("m3" if mode in (CorrectionMode.M3, CorrectionMode.HOLD_M3) else
                     "initial" if mode in (CorrectionMode.INITIAL, CorrectionMode.INITIAL_FALLBACK) else None)
        if authority is None:
            self._last = None
            return DerivativeResult(None, "unsupported_correction_authority")
        current = signal.source_t, signal.value, correction.offset, authority
        previous = self._last
        if previous is None:
            self._last = current
            return DerivativeResult(None, "frame_discontinuity" if discontinuity else "derivative_warmup")
        old_t, old_r, old_offset, old_authority = previous
        if authority != old_authority:
            self._last = current
            return DerivativeResult(None, "correction_handover")
        if signal.source_t == old_t:
            # Do not promote an offset-recorrected held value to a new sample.
            if abs((signal.value+correction.offset)-(old_r+old_offset)) > 1e-12:
                self._last = None
                return DerivativeResult(None, "held_raw_value_changed")
            return DerivativeResult(None, "held_gyro")
        self._last = current
        dt = signal.source_t-old_t
        if dt <= 0 or dt > .025:
            return DerivativeResult(None, "sample_time_gap_or_backward")
        offset_delta = correction.offset-old_offset
        if abs(offset_delta) > .001:
            return DerivativeResult(None, "correction_offset_jump")
        value = (signal.value-old_r)/dt
        if not _finite_number(value):
            return DerivativeResult(None, "nonfinite_derivative")
        return DerivativeResult(Signal(value, True, signal.source_t), "available", (old_t, signal.source_t),
                                offset_delta, offset_delta/dt)


def aligned_observation(mapped, derivative):
    if derivative.signal is None:
        return None, derivative.reason
    if mapped.vy is None:
        return None, "vy_evidence_unavailable"
    if mapped.frame.ay_corr.signal is None or derivative.signal.source_t != mapped.frame.ay_corr.signal.source_t:
        return None, "target_source_mismatch"
    frame = mapped.frame
    sources = tuple(getattr(frame, key).signal.source_t for key in ("v", "delta_road", "r_corr", "ay_corr"))+(mapped.vy.signal.source_t,)
    return RegressionObservation(frame.frame_id, frame.m3_epoch, frame.t, sources,
                                 frame.ay_corr.signal, derivative.signal), "aligned"
