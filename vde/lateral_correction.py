"""Apply explicitly approved bias AND gravity corrections; never infer zero.

This is a normalization boundary, not a bank/accelerometer-bias estimator.
The upstream producer must establish the gravity projection at the sensor
and the calibration health, frame and clock. Reference/truth is not an input.
"""

from dataclasses import dataclass

from .bias_removal import Signal, _finite_number
from .excitation_adapter import DeclaredLateralCorrection
from .excitation_gate import Correction


@dataclass(frozen=True)
class LateralCorrectionResult:
    declaration: DeclaredLateralCorrection | None
    reason: str


def declare_lateral_correction(sample, *, bias_mps2: Signal | None,
                               gravity_projection_mps2: Signal | None,
                               approved: bool, provenance: str, max_evidence_age_s: float):
    """Subtract approved offsets and preserve the raw observation timestamp.

    Evidence must already be available and refer to the raw measurement time
    or earlier; held/recomputed evidence must not refresh source_t. Age is
    measured at the current estimate time. Zero offsets require the same
    explicit approval and evidence as any other value. Bias/gravity signals
    are already on the sample's declared clock and in m/s2.
    """
    if not _finite_number(max_evidence_age_s) or max_evidence_age_s < 0:
        raise ValueError("finite nonnegative correction evidence age required")
    if approved is not True:
        return LateralCorrectionResult(None, "correction_unapproved")
    if (not isinstance(provenance, str) or not provenance.strip()
            or any(token in provenance.lower() for token in ("truth", "reference", "gt:"))):
        return LateralCorrectionResult(None, "correction_provenance_unavailable")
    raw = sample.raw.ay
    for name, signal in (("raw_ay", raw), ("bias", bias_mps2), ("gravity", gravity_projection_mps2)):
        if not isinstance(signal, Signal):
            return LateralCorrectionResult(None, name + "_unavailable")
        if (signal.valid is not True or not _finite_number(signal.value)
                or not _finite_number(signal.source_t)):
            return LateralCorrectionResult(None, name + "_invalid")
        if not _finite_number(sample.raw.t) or signal.source_t > sample.raw.t:
            return LateralCorrectionResult(None, name + "_future")
        if sample.raw.t - signal.source_t > max_evidence_age_s:
            return LateralCorrectionResult(None, name + "_stale")
    if max(bias_mps2.source_t, gravity_projection_mps2.source_t) > raw.source_t:
        return LateralCorrectionResult(None, "correction_effective_time_mismatch")
    offset = bias_mps2.value + gravity_projection_mps2.value
    value = raw.value - offset
    if not _finite_number(offset) or not _finite_number(value):
        return LateralCorrectionResult(None, "nonfinite_correction")
    evidence_t = min(bias_mps2.source_t, gravity_projection_mps2.source_t)
    declaration = DeclaredLateralCorrection(
        sample.raw.frame_id, sample.m3_epoch, sample.raw.coordinate_contract,
        Signal(value, True, raw.source_t), Correction(True, offset, evidence_t), provenance,
    )
    return LateralCorrectionResult(declaration, "declared")
