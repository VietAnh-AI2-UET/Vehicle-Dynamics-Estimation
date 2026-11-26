"""Explicitly permitted M6 point-estimate trial; never writes parameters to M3.

The old RegressionObservation.ay_corr API is not used: the force response keeps
gravity. M3/M5 packets and their learning locks remain intact. Only this isolated
consumer owns learned ratios. RLS covariance remains a conditional proxy, not
calibrated confidence under shared posterior history/errors in variables.
"""
from dataclasses import dataclass
from math import atan2, isfinite

import numpy as np

from .ay_bias_pilot import nominal_signature
from .backend_contract import validate_parameter_read
from .lateral_calibration import SensorBinding, provenance_ok
from .m3_m5_observation import M3M5Observer
from .parameter_rls import CorneringRLS, RLSReason, _validate_covariance


@dataclass(frozen=True)
class IsolatedPermit:
    binding: SensorBinding
    m3_epoch: int
    nominal_signature: tuple
    information_t: float
    valid_until_t: float
    provenance: str
    imu_rate_hz: int = 100
    scope: str = 'isolated_M6_point_trial_no_M3_feedback_no_UI'

    def valid_at(self, packet, nominal):
        return (self.scope == 'isolated_M6_point_trial_no_M3_feedback_no_UI'
            and self.imu_rate_hz == 100 and self.binding == SensorBinding.from_sample(packet.sample, packet.clock_id)
            and self.m3_epoch == packet.sample.m3_epoch and self.nominal_signature == nominal_signature(nominal)
            and provenance_ok(self.provenance) and isfinite(self.information_t) and isfinite(self.valid_until_t)
            and self.information_t <= packet.sample.raw.t <= self.valid_until_t)


def endpoint_design(packet, nominal):
    """Geometric-slip regressor/Jacobian in the native 10-state coordinates.

    M5 retains its frozen small-slip excitation design; this force contract uses
    the actual geometric-slip law/augmented control means of the joint M3 model.
    No tyre/inertia nuisance means are learned or fed back into this regressor.
    """
    out, s = packet.estimate, packet.sample
    x, p = np.asarray(out.native.state, dtype=float), np.asarray(out.native.covariance, dtype=float)
    if (x.shape != (10,) or p.shape != (10, 10) or not np.isfinite(x).all() or not np.isfinite(p).all()
            or not np.allclose(p, p.T, rtol=0, atol=1e-12) or np.linalg.eigvalsh(p).min() < -1e-9
            or tuple(x[4:8]) != (1., 1., 1., 0.)):
        raise ValueError('native covariance or nominal nuisance means invalid')
    v = s.raw.ego.v.value - x[8]
    delta = (s.steering_wheel_angle.value - x[9]) / nominal.steering_ratio
    if v <= .5:
        raise ValueError('physical speed domain')
    front, rear = x[0] + nominal.lf_m * x[1], x[0] - nominal.lr_m * x[1]
    af, ar = delta - atan2(front, v), -atan2(rear, v)
    rho = nominal.inertia_kgm2 / nominal.mass_kg
    phi = np.array([[af, ar], [nominal.lf_m * af / rho, -nominal.lr_m * ar / rho]])
    df, dr = np.zeros(10), np.zeros(10)
    df[0], df[1], df[8], df[9] = (-v / (v*v + front*front),
        -nominal.lf_m*v / (v*v + front*front), -front / (v*v + front*front), -1 / nominal.steering_ratio)
    dr[0], dr[1], dr[8] = (-v / (v*v + rear*rear),
        nominal.lr_m*v / (v*v + rear*rear), -rear / (v*v + rear*rear))
    jac = np.array([[df, dr], [nominal.lf_m*df/rho, -nominal.lr_m*dr/rho]])
    return phi, jac


def raw_wheel_yaw(packet):
    e, wheels = packet.model_evidence.sensors, packet.sample.raw.ego.wheels
    fl, fr, rl, rr = (w.value for w in wheels)
    return ((fr - fl) + (rr - rl)) / (2 * e.track_m)


@dataclass(frozen=True)
class ForceInterval:
    start: object  # original ObservationPacket, with every covariance/evidence field
    end: object
    start_decision: object
    end_decision: object
    source_start_t: float
    source_end_t: float
    response: tuple  # [average specific-force, interval-average wheel yaw acceleration]
    regressor: tuple
    valid_until_t: float
    response_kind: str = 'specific_force_and_wheel_yaw_interval_average'
    regressor_kind: str = 'joint_geometric_slip_augmented_controls_trapezoid'
    uncertainty_scope: str = 'conditional_marginal_bound_shared_state_raw_and_cross_time_correlation_unknown'


@dataclass(frozen=True)
class IntervalResult:
    observation: ForceInterval | None
    reason: str


def _endpoint_valid(packet, decision, nominal, permit):
    s, out, t = packet.sample, packet.estimate, packet.sample.raw.t
    if (not permit.valid_at(packet, nominal) or decision.frame_id != s.raw.frame_id
            or decision.m3_epoch != s.m3_epoch or decision.clock_id != packet.clock_id or decision.t != t
            or not decision.gate_open or not decision.state_qualified or not decision.correction_qualified
            or decision.prediction or decision.degraded or not out.native.valid
            or out.frame_id != s.raw.frame_id or out.m3_epoch != s.m3_epoch or out.t != t
            or out.clock_id != packet.clock_id or out.coordinate_contract != s.raw.coordinate_contract
            or not out.m6_locked or out.learning_allowed or out.parameter_version != 0
            or packet.model_evidence is None or not packet.model_evidence.valid_at(permit.binding, t, nominal)):
        raise ValueError('identity, lease, permit, native qualification or M5 mismatch')
    validate_parameter_read(packet.parameters, s, packet.clock_id, 'M6.nominal_only', nominal)
    if packet.parameters.version != 0 or packet.parameters.ratios != (nominal.cf_n_per_rad / nominal.mass_kg,
            nominal.cr_n_per_rad / nominal.mass_kg):
        raise ValueError('M3 nominal parameter version/ratios changed')
    signals = (s.raw.ay, s.raw.ego.v, s.steering_wheel_angle, *(s.raw.ego.wheels or ()))
    if len(signals) != 7 or any(sig is None or sig.valid is not True or sig.value is None
            or not isfinite(sig.value) or sig.source_t != t for sig in signals):
        raise ValueError('coincident original AY/control/four-wheel source required')
    if (not decision.specific_ay.available or decision.specific_ay.target_t != t
            or decision.specific_ay.source_t != s.raw.ay.source_t or not decision.specific_ay.evidence
            or decision.specific_ay.value != s.raw.ay.value - out.ay_bias.value
            or not decision.specific_ay.information_t <= t <= decision.specific_ay.valid_until_t
            or not np.isclose(out.ay_corr.value, s.raw.ay.value - out.gravity.value - out.ay_bias.value, atol=1e-12, rtol=0)):
        raise ValueError('force/kinematic semantics or original source/lease invalid')
    endpoint_design(packet, nominal)


class ForceIntervalBuilder:
    """Nonoverlapping endpoint pairs; any M5 close clears the pending pair.

    At 100Hz IMU/50Hz wheels, targets occur at most every40ms. A held wheel tick
    never becomes a new derivative source. Trapezoids approximate the interval
    force/moment law; they do not align an interval derivative to an endpoint.
    """
    def __init__(self, nominal, permit):
        self.nominal, self.permit = nominal, permit
        self._anchor = self._last = None

    def update(self, packet, decision):
        s, t = packet.sample, packet.sample.raw.t
        stamp = (s.raw.frame_id.session_id, s.raw.frame_id.sensor_epoch, s.m3_epoch,
                 packet.clock_id, s.raw.frame_id.cycle_id, t)
        discontinuity = self._last is not None and (stamp[:4] != self._last[:4]
            or stamp[4] != self._last[4] + 1 or abs(t - self._last[5] - .01) > 1e-9)
        self._last = stamp
        def closed(reason):
            self._anchor = None
            return IntervalResult(None, reason)
        if discontinuity:
            return closed('interval_identity_or_cadence_discontinuity')
        if not isinstance(self.permit, IsolatedPermit) or not self.permit.valid_at(packet, self.nominal):
            return closed('isolated_trial_permit_invalid')
        if not decision.gate_open:
            return closed('m5_closed:' + decision.reason)
        if not decision.state_qualified or decision.prediction or decision.degraded:
            return closed('interval_state_unqualified')
        wheels = s.raw.ego.wheels or ()
        if len(wheels) != 4:
            return closed('interval_four_wheels_required')
        if not all(w.source_t == t for w in wheels):
            return IntervalResult(None, 'held_wheel_no_derivative')
        try:
            _endpoint_valid(packet, decision, self.nominal, self.permit)
            if not decision.observation_added:
                return closed('no_new_m5_observation')
            if self._anchor is None:
                self._anchor = packet, decision
                return IntervalResult(None, 'interval_pair_warmup')
            start, old_d = self._anchor
            self._anchor = None  # consume pair also on rejection; never reuse a raw endpoint
            dt = t - start.sample.raw.t
            if not 0 < dt <= .025 + 1e-9:
                return closed('interval_source_gap')
            _endpoint_valid(start, old_d, self.nominal, self.permit)
            phi0, _ = endpoint_design(start, self.nominal)
            phi1, _ = endpoint_design(packet, self.nominal)
            response = ((old_d.specific_ay.value + decision.specific_ay.value) / 2,
                        (raw_wheel_yaw(packet) - raw_wheel_yaw(start)) / dt)
            until = min(old_d.valid_until_t, decision.valid_until_t, self.permit.valid_until_t,
                        old_d.specific_ay.valid_until_t, decision.specific_ay.valid_until_t)
            if t > until:
                return closed('interval_original_evidence_expired')
            return IntervalResult(ForceInterval(start, packet, old_d, decision, start.sample.raw.t, t,
                response, tuple(map(tuple, (phi0 + phi1) / 2)), until), 'force_interval_available')
        except (ValueError, TypeError, AttributeError, FloatingPointError, np.linalg.LinAlgError):
            return closed('force_interval_contract_invalid')


def residual_covariance_bound(obs, theta, nominal):
    """Four-block upper bound, no assertion of zero raw/posterior/time cross terms.

    For any joint PSD C with block marginals C_i, k*blockdiag(C_i) >= C.
    Raw [AY,wheel] block itself uses 2diag marginals, bounding unknown within-
    block correlation. J includes shared response/regressor state dependence.
    This is a linearized marginal bound, not a whitening or parameter posterior.
    """
    dt = obs.source_end_t - obs.source_start_t
    terms = []
    for packet, sign in ((obs.start, -1.), (obs.end, 1.)):
        _, dphi = endpoint_design(packet, nominal)
        j = -.5 * np.einsum('rcs,c->rs', dphi, np.asarray(theta))
        j[0, 3] -= .5
        track_scale = 1. + packet.estimate.native.state[7]
        j[1, 7] -= sign * raw_wheel_yaw(packet) / (dt * track_scale ** 2)
        p = np.asarray(packet.estimate.native.covariance)
        terms.append(j @ p @ j.T)
        e = packet.model_evidence
        raw_bound = 2 * np.diag([e.ay_sigma_mps2 ** 2, e.sensors.wheel_sigma_mps ** 2 / e.sensors.track_m ** 2])
        jr = np.diag([.5, sign / (dt * track_scale)])
        terms.append(jr @ raw_bound @ jr.T)
    bound = 4 * sum(terms)
    return (bound + bound.T) / 2, tuple(tuple(map(tuple, a)) for a in terms)


@dataclass(frozen=True)
class IsolatedStep:
    result: object  # RLSResult; own point-estimate trial only
    reason: str
    interval: ForceInterval | None
    residual_bound: tuple | None
    noise_covariance: tuple | None
    UI_M6_locked: bool = True
    M3_parameter_version: int = 0
    applied_to_M3: bool = False
    covariance_kind: str = 'conditional_RLS_proxy_not_calibrated_under_shared_posterior_history'


class IsolatedForceRLS(CorneringRLS):
    """Same numerical RLS core, explicit force contract instead of ay_corr API."""
    def __init__(self, nominal, config, permit):
        if (not isinstance(permit, IsolatedPermit) or permit.imu_rate_hz != 100
                or permit.scope != 'isolated_M6_point_trial_no_M3_feedback_no_UI'
                or permit.nominal_signature != nominal_signature(nominal) or not provenance_ok(permit.provenance)
                or not isfinite(permit.information_t) or not isfinite(permit.valid_until_t)
                or not permit.information_t <= permit.valid_until_t):
            raise ValueError('explicit isolated 100Hz permit required')
        super().__init__(nominal, config)
        self.nominal, self.permit = nominal, permit
        self._last_endpoint = None

    def update_force(self, packet, decision, built):
        obs = built.observation
        def skipped(reason, rls_reason=RLSReason.OBSERVATION):
            return IsolatedStep(self.result(rls_reason), reason, obs, None, None)
        fid, t = packet.sample.raw.frame_id, packet.sample.raw.t
        identity = (fid.session_id, fid.sensor_epoch, packet.sample.m3_epoch, packet.clock_id)
        if not self.permit.valid_at(packet, self.nominal):
            return skipped('isolated_trial_permit_invalid', RLSReason.IDENTITY)
        if self._identity is None: self._identity = identity
        if self._identity != identity:
            return skipped('trial_identity_changed_new_instance_required', RLSReason.IDENTITY)
        if self._cycle is not None and (fid.cycle_id <= self._cycle or t <= self._time):
            return skipped('duplicate_or_backward_frame', RLSReason.REPLAY)
        self._cycle, self._time = fid.cycle_id, t
        if not decision.gate_open:
            return skipped('m5_closed:' + decision.reason, RLSReason.GATE_CLOSED)
        if obs is None:
            return skipped(built.reason, RLSReason.NO_NEW_OBSERVATION)
        try:
            if (obs.end != packet or obs.end_decision != decision or obs.source_end_t != t
                    or obs.source_start_t != obs.start.sample.raw.t or not 0 < t - obs.source_start_t <= .025 + 1e-9
                    or obs.valid_until_t < t or obs.response_kind != 'specific_force_and_wheel_yaw_interval_average'
                    or obs.regressor_kind != 'joint_geometric_slip_augmented_controls_trapezoid'
                    or t - obs.source_start_t > self.config.max_skew_s + 1e-9
                    or not decision.observation_added
                    or self._last_endpoint is not None and obs.source_start_t <= self._last_endpoint):
                return skipped('force_interval_identity_timing_semantics_or_reuse')
            _endpoint_valid(obs.start, obs.start_decision, self.nominal, self.permit)
            _endpoint_valid(obs.end, obs.end_decision, self.nominal, self.permit)
            a, _ = endpoint_design(obs.start, self.nominal)
            b, _ = endpoint_design(obs.end, self.nominal)
            phi = (a + b) / 2
            dt = t - obs.source_start_t
            expected = ((obs.start_decision.specific_ay.value + decision.specific_ay.value) / 2,
                        (raw_wheel_yaw(packet) - raw_wheel_yaw(obs.start)) / dt)
            if not np.array_equal(phi, obs.regressor) or not np.array_equal(expected, obs.response):
                return skipped('force_response_or_regressor_not_bound_to_source_packets')
            self._last_endpoint = t
            with np.errstate(over='raise', invalid='raise', divide='raise'):
                bound, _ = residual_covariance_bound(obs, self._theta, self.nominal)
                noise = np.diag(self.config.measurement_variances) + bound
                _validate_covariance(noise)
                y = np.asarray(obs.response)
                prior = self._p / self.config.forgetting
                innovation_cov = noise + phi @ prior @ phi.T
                gain = np.linalg.solve(innovation_cov, phi @ prior).T
                theta = self._theta + gain @ (y - phi @ self._theta)
                residual = np.eye(2) - gain @ phi
                covariance = residual @ prior @ residual.T + gain @ noise @ gain.T
                covariance = (covariance + covariance.T) / 2
                _validate_covariance(covariance)
                if not np.isfinite(theta).all(): raise ValueError('nonfinite ratios')
                if not self._in_bounds(theta):
                    return skipped('candidate_out_of_bounds', RLSReason.BOUNDS)
        except (ValueError, TypeError, AttributeError, FloatingPointError, np.linalg.LinAlgError):
            return skipped('force_interval_numeric_or_contract_invalid', RLSReason.NUMERIC)
        self._theta, self._p = theta, covariance
        self._count += 1
        return IsolatedStep(self.result(RLSReason.UPDATED), 'isolated_force_RLS_updated', obs,
                            tuple(map(tuple, bound)), tuple(map(tuple, noise)))


class IsolatedForceExperiment:
    """Only the consumer adapts; no setter/feedback path to the original M3 DTO."""
    def __init__(self, nominal, permit, temporal, richness, rls):
        self.observer = M3M5Observer(nominal, permit.binding, temporal, richness)
        self.builder = ForceIntervalBuilder(nominal, permit)
        self.estimator = IsolatedForceRLS(nominal, rls, permit)

    def step(self, packet):
        decision = self.observer.update(packet)
        built = self.builder.update(packet, decision)
        return decision, self.estimator.update_force(packet, decision, built)
