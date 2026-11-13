"""MB-2 parameter output selection; no mutation or feedback into M3/M6.

An invalid/unqualified current state estimate selects declared nominal
parameters and keeps state validity false. A healthy estimate with a closed
excitation gate retains accepted adaptive parameters. This is a per-frame
prototype policy, not a controller fallback or autonomous recovery design.
"""

from dataclasses import dataclass
from enum import Enum
from math import isclose

from .bias_feedback import FrameId
from .bias_removal import _finite_number
from .parameter_rls import RLSReason, RLSResult
from .state_estimator import EKFHealth, EKFResult, NominalVehicleParameters


class ParameterSource(str, Enum):
    NOMINAL_FALLBACK = "nominal_fallback"
    NOMINAL_INITIAL = "nominal_initial"
    ADAPTED_UPDATED = "adapted_updated"
    ADAPTED_HELD = "adapted_held"


@dataclass(frozen=True)
class ParameterSelection:
    frame_id: FrameId
    m3_epoch: int
    t: float
    source: ParameterSource
    ratios: tuple[float, float]
    kus_rad_per_mps2: float
    state_valid: bool
    fallback_active: bool
    reason: str


def _valid_adaptation(result):
    if (not isinstance(result, RLSResult) or type(result.update_count) is not int or result.update_count < 0
            or type(result.updated) is not bool or not isinstance(result.reason, RLSReason)
            or result.updated != (result.reason is RLSReason.UPDATED)
            or (result.updated and result.update_count == 0)):
        return False
    theta, p = result.theta, result.covariance
    if (not isinstance(theta, (tuple, list)) or len(theta) != 2
            or any(not _finite_number(x) or x <= 0 for x in theta)
            or not isinstance(p, (tuple, list)) or len(p) != 2
            or any(not isinstance(row, (tuple, list)) or len(row) != 2 for row in p)
            or any(not _finite_number(x) for row in p for x in row)):
        return False
    determinant = p[0][0] * p[1][1] - p[0][1] * p[1][0]
    return (p[0][0] > 0 and p[1][1] > 0 and _finite_number(determinant)
            and determinant > 0 and isclose(p[0][1], p[1][0], rel_tol=0., abs_tol=1e-12))


def select_parameters(nominal: NominalVehicleParameters, frame, estimate, adaptation, *, gate_open):
    """Select a current parameter output; never overwrite RLS theta/P.

    Predict-only M3 remains usable only while its lateral AND yaw-bias flags
    remain qualified. Startup, missing/stale controls and expired information
    select nominal with state_valid=False. Numerical/protocol/bounds failures
    also select nominal. Ordinary missing regression information is a skip,
    so a closed gate alone does not revoke a healthy accepted parameter set.
    No latching or requalification beyond the current M3/RLS contract is added.
    """
    if not isinstance(nominal, NominalVehicleParameters):
        raise ValueError("validated nominal parameters required")
    if (not isinstance(frame.frame_id, FrameId) or not _finite_number(frame.t)
            or type(frame.m3_epoch) is not int or frame.m3_epoch < 0 or type(gate_open) is not bool):
        raise ValueError("current frame identity/time and boolean gate permission required")
    original = (nominal.cf_n_per_rad / nominal.mass_kg, nominal.cr_n_per_rad / nominal.mass_kg)

    def output(source, ratios, valid, reason):
        kus = (nominal.lr_m / ratios[0] - nominal.lf_m / ratios[1]) / (nominal.lf_m + nominal.lr_m)
        return ParameterSelection(frame.frame_id, frame.m3_epoch, frame.t, source, ratios, kus,
                                  valid, source is ParameterSource.NOMINAL_FALLBACK, reason)

    def fallback(reason):
        return output(ParameterSource.NOMINAL_FALLBACK, original, False, reason)

    if not isinstance(estimate, EKFResult):
        return fallback("m3_unavailable")
    if (estimate.frame_id != frame.frame_id or estimate.t != frame.t
            or estimate.feedback.m3_epoch != frame.m3_epoch):
        return fallback("m3_frame_mismatch")
    if (estimate.lateral_valid is not True or estimate.yaw_bias_valid is not True
            or estimate.health not in (EKFHealth.TRACKING, EKFHealth.PREDICT_ONLY)):
        return fallback("m3_" + estimate.health.value)
    if (any(not _finite_number(value) for value in
            (estimate.vy_mps, estimate.yaw_rate_radps, estimate.sideslip_rad,
             estimate.total_yaw_bias_radps, estimate.information_t))
            or estimate.information_t > frame.t):
        return fallback("invalid_m3_state")
    if not _valid_adaptation(adaptation):
        return fallback("invalid_parameter_state")
    if adaptation.reason in (RLSReason.NUMERIC, RLSReason.BOUNDS, RLSReason.IDENTITY, RLSReason.REPLAY):
        return fallback("m6_" + adaptation.reason.value)
    if adaptation.updated and (not gate_open or adaptation.reason is not RLSReason.UPDATED):
        return fallback("update_without_current_permission")
    if adaptation.update_count == 0:
        return output(ParameterSource.NOMINAL_INITIAL, original, True, "no_accepted_parameter_update")
    source = ParameterSource.ADAPTED_UPDATED if adaptation.updated else ParameterSource.ADAPTED_HELD
    return output(source, tuple(adaptation.theta), True,
                  "accepted_update" if adaptation.updated else "held_" + adaptation.reason.value)
