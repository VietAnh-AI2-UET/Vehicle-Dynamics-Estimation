"""Opt-in M3 -> M5 shadow observer. No learning authority or estimator feedback.

The legacy gate's EKFHealth/r_corr contract cannot describe joint wheel/AY M3.
This adapter retains the ORIGINAL objects and consumes native qualification;
it never manufactures EKF health, a gyro correction, or a current source time.
ay_corr is kinematic AY_raw-gravity-b_ay. specific_ay is force/mass AY_raw-b_ay.
Both share the nominal Cf/Cr/Iz posterior with vy; neither is a new measurement.
"""
from collections import deque
from dataclasses import dataclass
from math import isfinite

import numpy as np

from .ay_bias_pilot import AyModelEvidence
from .backend_contract import validate_parameter_read
from .excitation_richness import NominalGeometry, physical_design, scaled_design
from .integrated_state_b import IntegratedSession, JointNative, ay_correction_bound
from .lateral_calibration import SensorBinding, provenance_ok
from .simulation_estimates import SimulationChannel, unavailable
from .state_continuity import ContinuousSession


@dataclass(frozen=True)
class ObservationPacket:
    sample: object
    estimate: object
    model_evidence: AyModelEvidence | None
    parameters: object
    clock_id: str


@dataclass(frozen=True)
class ObservationDecision:
    frame_id: object
    m3_epoch: int
    t: float
    clock_id: str
    gate_open: bool
    reason: str
    blockers: tuple
    numerical_available: bool
    prediction: bool
    degraded: bool
    state_qualified: bool
    correction_qualified: bool
    native_qualified: bool
    dwell_frames: int
    observations: int
    observation_added: bool
    oldest_source_t: float | None
    strength: float | None
    singular_ratio: float | None
    variation: float | None
    support: tuple
    valid_until_t: float | None
    specific_ay: SimulationChannel
    physical_design: tuple | None
    threshold_mode: str
    # A shadow OPEN is a diagnostic, NEVER permission to learn.
    m6_locked: bool = True
    learning_allowed: bool = False
    m6_updates: int = 0
    correction_independent_measurements: int = 0
    uncertainty_scope: str = 'conditional_nominal_Cf_Cr_Iz;shared_AY_wheel_posterior;uncalibrated'


class M3M5Observer:
    """Same signed thresholds, dwell, scaling/window/limits as the legacy M5.

    Strict admission: prediction/degraded points close immediately, even when
    native.valid is True on a regular 50 Hz source hold. This intentionally can
    prevent a 3-frame dwell at 50 Hz; no hidden resampling/relaxed policy.
    Acquisition information_t is an evidence declaration time, NOT the time of
    the latest measurement. Check its original lease separately from source
    freshness. Raw source relabel checks never compare evolving posterior means.
    """
    def __init__(self, nominal, binding, temporal, richness):
        self.nominal, self.binding = nominal, binding
        self.temporal, self.richness = temporal, richness
        self.geometry = NominalGeometry(nominal.lf_m, nominal.lr_m,
                                        nominal.inertia_kgm2 / nominal.mass_kg)
        self._last = self._epoch = None
        self._seen = {}
        self._clear()

    def _clear(self):
        self._open, self._dwell = False, 0
        self._window = deque(maxlen=self.richness.capacity)
        self._accepted = None

    def update(self, packet):
        s, out, e, params = packet.sample, packet.estimate, packet.model_evidence, packet.parameters
        raw, t, fid = s.raw, s.raw.t, s.raw.frame_id
        c, r = self.temporal.entry, self.richness
        was_open = self._open
        active = self.temporal.exit_config() if was_open else c
        blockers = []
        def block(why):
            if why not in blockers:
                blockers.append(why)

        if (SensorBinding.from_sample(s, packet.clock_id) != self.binding
                or out.frame_id != fid or out.m3_epoch != s.m3_epoch or out.t != t
                or out.clock_id != packet.clock_id or out.coordinate_contract != raw.coordinate_contract
                or raw.ego.t != t):
            block('identity_clock_epoch_or_target_mismatch')
        if self._epoch is not None and s.m3_epoch != self._epoch:
            block('m3_epoch_changed')
            self._seen.clear()
        if self._last is not None:
            if fid.cycle_id != self._last[0] + 1:
                block('cycle_discontinuity')
            if abs(t - self._last[1] - .01) > self.temporal.cadence_tolerance_s:
                block('time_discontinuity')
        self._last, self._epoch = (fid.cycle_id, t), s.m3_epoch
        if not isinstance(e, AyModelEvidence) or not e.valid_at(self.binding, t, self.nominal):
            block('model_sensor_projection_evidence_missing_invalid_or_expired')
        try:
            validate_parameter_read(params, s, packet.clock_id, 'M6.nominal_only', self.nominal)
            if (params.version != 0 or params.ratios != (self.nominal.cf_n_per_rad / self.nominal.mass_kg,
                    self.nominal.cr_n_per_rad / self.nominal.mass_kg) or out.parameter_version != params.version):
                block('nominal_parameter_version_or_ratios_mismatch')
        except (ValueError, AttributeError, TypeError):
            block('parameter_authority_or_identity_invalid')
        producer = out.bias_producer
        if (producer is None or producer.frame_id != fid or producer.m3_epoch != s.m3_epoch
                or producer.t != t or producer.clock_id != packet.clock_id):
            block('posterior_producer_identity_mismatch')
        if (out.m6_locked is not True or out.learning_allowed is not False
                or producer is not None and (producer.m6_locked is not True or producer.m6_updates != 0
                    or producer.learning_allowed is not False or producer.parameter_version != 0)):
            block('learning_lock_contract_violation')

        signals = dict(speed=raw.ego.v, steer=s.steering_wheel_angle, ay=raw.ay)
        wheels = raw.ego.wheels or ()
        if len(wheels) != 4:
            block('four_wheel_sources_required')
        signals.update({'wheel_' + str(i): w for i, w in enumerate(wheels)})
        source_times = []
        for name, sig in signals.items():
            if (sig is None or sig.valid is not True or sig.value is None or sig.source_t is None
                    or not isfinite(sig.value) or not isfinite(sig.source_t)):
                block(name + ':missing_or_invalid_source')
                continue
            source_times.append(sig.source_t)
            limit = (c.v_max_age_s if name == 'speed' else c.delta_road_max_age_s
                     if name == 'steer' else c.ay_corr_max_age_s if name == 'ay' else c.r_corr_max_age_s)
            if not 0 <= t - sig.source_t <= limit + 1e-9:
                block(name + ':future_or_stale_source')
            if isinstance(e, AyModelEvidence) and sig.source_t < max(e.information_t, e.sensors.information_t):
                block(name + ':source_precedes_evidence')
            old = self._seen.get(name)
            if old and (sig.source_t < old[0] or sig.source_t == old[0] and sig.value != old[1]):
                block(name + ':source_relabel_or_reversal')
            else:
                self._seen[name] = (sig.source_t, sig.value)
        if source_times and max(source_times) - min(source_times) > c.max_skew_s + 1e-9:
            block('source_skew')

        channels = dict(vy=out.vy, yaw=out.yaw, gravity=out.gravity, ay_bias=out.ay_bias, ay_corr=out.ay_corr)
        numerical = all(ch.available for ch in channels.values())
        prediction = any('prediction' in ch.quality for ch in channels.values())
        if producer is not None:
            prediction |= producer.ay_bias.available and not producer.ay_bias.updated
            prediction |= getattr(producer, 'continuity', 'normal') == 'coasting'
        degraded = any(ch.quality.startswith('degraded') for ch in channels.values())
        native_qualified = out.native.valid is True
        for name, ch in channels.items():
            if not ch.available:
                block(name + ':unavailable:' + ch.reason)
            elif (ch.target_t != t or not ch.evidence or not all(provenance_ok(v) for v in ch.evidence)
                    or not ch.information_t <= ch.source_t <= t <= ch.valid_until_t
                    or t - ch.source_t > r.vy_max_age_s + 1e-9):
                block(name + ':evidence_target_or_lease_invalid')
            elif ch.quality not in (('online_tracking',) if name == 'ay_bias' else ('model_estimate',)):
                block(name + ':quality_not_learning_qualified')
        if prediction:
            block('prediction_not_learning_qualified')
        if degraded:
            block('degraded_uncertainty_not_learning_qualified')
        if not native_qualified:
            block('native_state_unqualified:' + out.native.reason)

        support = tuple(producer.ay_bias.support) if producer is not None else ()
        support_map = dict(support)
        for name in ('ay', 'wheel_yaw', 'speed', 'steer'):
            st = support_map.get(name)
            if st is None or not isfinite(st) or not 0 <= t - st <= c.r_corr_max_age_s + 1e-9:
                block('posterior_support_missing_future_or_stale:' + name)
        if all(name in support_map for name in ('ay', 'wheel_yaw', 'speed', 'steer')):
            if (raw.ay is None or raw.ay.source_t is None or support_map['ay'] > raw.ay.source_t
                    or not wheels or any(w.source_t is None or support_map['wheel_yaw'] > w.source_t for w in wheels)
                    or raw.ego.v is None or raw.ego.v.source_t is None or support_map['speed'] > raw.ego.v.source_t
                    or s.steering_wheel_angle is None or s.steering_wheel_angle.source_t is None
                    or support_map['steer'] > s.steering_wheel_angle.source_t):
                block('posterior_support_not_bound_to_original_sources')
            if producer.ay_bias.source_t != max(support_map['ay'], support_map['wheel_yaw']):
                block('posterior_source_time_not_original_measurement_support')
            if ('ay' in producer.source_updates and support_map['ay'] != t
                    or 'wheel_yaw' in producer.source_updates and (support_map['wheel_yaw'] != t
                        or not all(w.source_t == t for w in wheels))
                    or any(name not in ('ay', 'wheel_yaw') for name in producer.source_updates)):
                block('measurement_update_not_bound_to_original_source')

        specific = unavailable(t, 'specific_force_requires_qualified_correction_components')
        design = None
        covariance_ok = False
        try:
            x, p = np.asarray(out.native.state, dtype=float), np.asarray(out.native.covariance, dtype=float)
            if (x.shape != (10,) or p.shape != (10, 10) or out.native.state_names != JointNative.__dataclass_fields__['state_names'].default
                    or not np.isfinite(x).all() or not np.isfinite(p).all()
                    or not np.allclose(p, p.T, rtol=0, atol=1e-12) or np.linalg.eigvalsh(p).min() < -1e-9
                    or producer.state != out.native.state or producer.covariance != out.native.covariance):
                raise ValueError('native covariance/producer mismatch')
            covariance_ok = True
            if tuple(x[4:8]) != (1., 1., 1., 0.) or 'conditional_nominal_Cf_Cr_Iz' not in out.assumptions:
                block('joint_posterior_nominal_parameter_assumptions_missing_or_changed')
            if numerical:
                point = producer.ay_bias
                if (not point.available or not point.evidence or out.native.state != producer.state
                        or any(ch.source_t != point.source_t or ch.information_t != point.information_t
                               or ch.valid_until_t > point.valid_until_t for name, ch in channels.items()
                               if name != 'ay_corr')
                        or out.ay_corr.information_t != point.information_t
                        or out.ay_corr.valid_until_t > min(point.valid_until_t, raw.ay.source_t + c.ay_corr_max_age_s)
                        or point.updated is not bool(producer.source_updates)):
                    block('channels_not_bound_to_original_posterior_support_or_lease')
                for name, i in (('vy', 0), ('yaw', 1), ('gravity', 2), ('ay_bias', 3)):
                    if channels[name].value != x[i] or channels[name].variance != p[i, i]:
                        block('channel_not_bound_to_joint_posterior:' + name)
                variance, bound = ay_correction_bound(e.ay_sigma_mps2 ** 2, p)
                if (out.correction_covariance_kind != 'upper_bound_unknown_raw_AY_posterior_correlation'
                        or not np.allclose(out.correction_covariance, bound, rtol=1e-12, atol=1e-14)
                        or not np.isclose(out.ay_corr.variance, variance, rtol=1e-12, atol=1e-14)):
                    block('correction_covariance_bound_or_provenance_invalid')
                if (raw.ay is None or raw.ay.value is None or out.ay_corr.source_t != raw.ay.source_t
                        or not np.isclose(out.ay_corr.value, raw.ay.value - x[2] - x[3], rtol=0, atol=1e-12)):
                    block('ay_corr_kinematic_semantics_or_source_mismatch')
        except (AttributeError, TypeError, ValueError, np.linalg.LinAlgError):
            block('native_or_correction_covariance_missing_invalid')

        # Qualification refers to this packet and conditional model, not ground truth.
        qualified = numerical and native_qualified and not prediction and not degraded and not blockers
        correction_qualified = qualified and out.ay_corr.quality == 'model_estimate'
        if numerical and out.ay_corr.quality != 'model_estimate':
            block('correction_quality_not_learning_qualified')
        if qualified and not correction_qualified:
            qualified = False
        expiry = min(ch.valid_until_t for ch in channels.values()) if numerical else None
        if qualified and covariance_ok:
            expiry = min(expiry, e.valid_until_t, e.sensors.valid_until_t, params.valid_until_t)
            specific = SimulationChannel(raw.ay.value - out.ay_bias.value, 'model_estimate',
                'specific_force_AY_raw-minus-b_ay;gravity_retained;shared_posterior_not_independent',
                t, raw.ay.source_t, out.ay_corr.information_t, expiry,
                2 * (e.ay_sigma_mps2 ** 2 + p[3, 3]), out.ay_corr.evidence)
        if not blockers:
            if raw.ego.v.value <= active.speed_threshold_mps:
                block('speed_threshold')
            if out.ay_corr.value <= active.ay_threshold_mps2:
                block('ay_threshold')
        added = False
        strength = ratio = variation = None
        if blockers:
            self._clear()
            reason = blockers[0]
        else:
            self._dwell = min(self.temporal.entry_dwell_frames, self._dwell + 1)
            while self._window and t - self._window[0][0] > r.window_s:
                self._window.popleft()
            times = tuple(support_map[name] for name in ('ay', 'wheel_yaw', 'speed', 'steer'))
            try:
                with np.errstate(over='raise', invalid='raise', divide='raise'):
                    args = (raw.ego.v.value, out.vy.value, s.steering_wheel_angle.value / self.nominal.steering_ratio,
                            out.yaw.value, self.geometry)
                    design = tuple(map(tuple, physical_design(*args)))
                    if self._accepted is None or all(a > b for a, b in zip(times, self._accepted)):
                        block_design = scaled_design(*args, r)
                        if not np.isfinite(block_design).all():
                            raise ValueError('nonfinite regressor')
                        self._window.append((min(times), block_design))
                        self._accepted, added = times, True
                    if self._window:
                        blocks = np.array([b for _, b in self._window])
                        singular = np.linalg.svd(blocks.reshape(-1, 2) / np.sqrt(len(blocks)), compute_uv=False)
                        strength = float(singular[-1])
                        ratio = float(singular[-1] / singular[0]) if singular[0] > 0 else 0.
                        variation = float(np.linalg.norm(blocks - blocks.mean(axis=0)) / np.sqrt(len(blocks)))
                    if self._dwell < self.temporal.entry_dwell_frames:
                        reason = 'dwell_pending'
                    elif len(self._window) < r.min_observations:
                        reason = 'window_warmup'
                    elif strength < r.min_strength:
                        reason = 'weak_information'
                    elif ratio < r.min_singular_ratio:
                        reason = 'poor_conditioning'
                    elif variation < r.min_variation:
                        reason = 'insufficient_variation'
                    else:
                        reason = 'richness_open'
                    # Legacy temporal hysteresis is active once DWELL passes,
                    # even if the separate information window is still closed.
                    self._open = self._dwell >= self.temporal.entry_dwell_frames
            except (ValueError, FloatingPointError, np.linalg.LinAlgError):
                block('richness_numeric_failure')
                self._clear()
                reason = blockers[0]
        return ObservationDecision(fid, s.m3_epoch, t, packet.clock_id, reason == 'richness_open', reason,
            tuple(blockers), numerical, bool(prediction), degraded, qualified, correction_qualified,
            native_qualified, self._dwell, len(self._window), added,
            self._window[0][0] if self._window else None, strength, ratio, variation,
            support, expiry, specific, design, 'exit' if was_open else 'entry')


class ObservationSession:
    """Explicit opt-in composition. Existing Integrated/Continuous code unchanged."""
    def __init__(self, settings, first_sample, *, temporal, richness, mode='integrated', **kwargs):
        if mode not in ('integrated', 'continuous'):
            raise ValueError('integrated or continuous mode required')
        cls = IntegratedSession if mode == 'integrated' else ContinuousSession
        self.runtime = cls(settings, first_sample, **kwargs)
        self.observer = M3M5Observer(settings.nominal, self.runtime.binding, temporal, richness)

    def step(self, sample, road_slope):
        out = self.runtime.step(sample, road_slope)
        packet = ObservationPacket(sample, out, self.runtime.backend.pilot.evidence,
                                   self.runtime.parameters, self.runtime.clock_id)
        return packet, self.observer.update(packet)
