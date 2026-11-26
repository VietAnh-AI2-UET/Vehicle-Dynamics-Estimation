"""One authoritative online state posterior, with the accepted bias channels.

The AY/bank/bias observer already estimates vy/r/g/bay jointly. Its posterior
is consumed directly as M3 state: no external-bias pseudo-measurement and no
second fusion of the same wheel/AY data. The longitudinal pilot handles
stationary AX bias and qualified turn prediction. Corrected gyro and AX are
output channels, not independent lateral aids.
No files, truth, simulator, M5 or M6. Nominal-model applicability is conditional.
"""
from dataclasses import dataclass, replace
from math import asin, atan2, cos, isfinite, radians, sin

import numpy as np

from .ay_bias_pilot import AyBiasPilot, AyModelEvidence, nominal_signature
from .backend_contract import ParameterSnapshot
from .lateral_calibration import SensorBinding
from .longitudinal_bias import LongitudinalBiasPilot
from .online_bias_pilot import BiasPilotEvidence
from .simulation_estimates import (GradeLowPass, ScalarNoiseEvidence, SimulationChannel,
                                  SimulationConfig, SimulationResult, unavailable)


@dataclass(frozen=True)
class IntegratedProfile:
    imu_rate_hz: int = 100
    speed_std_kmh: float = .1
    gyro_std_degs: float = .05
    ay_std_mps2: float = .05
    ax_std_mps2: float = .05
    slope_std_pct: float = .5

    def __post_init__(self):
        if type(self.imu_rate_hz) is not int or self.imu_rate_hz not in (50, 100):
            raise ValueError('integrated IMU rate must be 50 or 100 Hz')
        if any(not isfinite(v) or v <= 0 for v in vars(self).values()):
            raise ValueError('finite positive integrated acquisition profile required')


@dataclass(frozen=True)
class JointNative:
    valid: bool
    reason: str
    state: tuple | None
    covariance: tuple | None
    state_names: tuple = ('vy', 'r', 'gravity', 'b_ay', 'Cf_scale', 'Cr_scale',
                          'Iz_scale', 'track_error', 'held_speed_noise', 'held_steer_noise')


@dataclass(frozen=True)
class IntegratedResult(SimulationResult):
    gyro_corr: SimulationChannel | None = None
    ax_corr: SimulationChannel | None = None
    correction_covariance_kind: str = 'upper_bound_unknown_raw_AY_posterior_correlation'
    bias_consumption: tuple = (('b_ay', 'joint_M3_posterior_and_ay_corr'),
        ('b_r', 'gyro_corr_output;not_fused_as_independent_wheel_aid'),
        ('b_ax', 'ax_corr_output;not_a_lateral_dynamics_parameter'))
    bias_producer: object = None


def ay_correction_bound(raw_variance, posterior):
    """2 blockdiag(R,P[g,bay]) dominates EVERY feasible unknown cross block.

    If C=[[R,c],[c.T,P]], then 2 blockdiag(R,P)-C = D C D with
    D=diag(1,-1,-1), hence PSD. Zeros here belong to a covariance UPPER BOUND;
    they are not an assertion that the reused raw AY is independent of state.
    """
    p = np.asarray(posterior)
    sub = p[np.ix_([2, 3], [2, 3])]
    bound = np.zeros((3, 3))
    bound[0, 0], bound[1:, 1:] = 2 * raw_variance, 2 * sub
    w = np.array([1., -1., -1.])
    return float(w @ bound @ w), tuple(map(tuple, bound))


class IntegratedStateBackend:
    _pilot_type = AyBiasPilot

    def __init__(self, settings, model_evidence, slope_noise, config=SimulationConfig()):
        self.settings, self.evidence, self.slope_noise = settings, model_evidence, slope_noise
        self.pilot = self._pilot_type(settings, model_evidence)
        self.pilot.accepted = LongitudinalBiasPilot(model_evidence.sensors)
        self.grade = GradeLowPass(config)
        self._identity = None

    def step(self, sample, *, road_slope, clock_id, parameters):
        raw, t = sample.raw, sample.raw.t
        binding = SensorBinding.from_sample(sample, clock_id)
        identity = (binding, sample.m3_epoch)
        if identity != self._identity:
            self.grade.clear()
            self._identity = identity
        producer = self.pilot.step(sample, road_slope=road_slope, clock_id=clock_id, parameters=parameters)
        point = producer.ay_bias
        br, ax = producer.accepted_biases.yaw_bias, producer.accepted_biases.ax_bias
        grade = self.grade.update(road_slope, binding=binding, t=t, noise=self.slope_noise)
        empty = lambda why: unavailable(t, why)
        vy = beta = yaw = bank = gravity = bay = ay = empty(producer.reason)
        cc = None

        def bias_channel(p, consumption):
            if not p.available:
                return empty(p.reason)
            return SimulationChannel(p.value, 'online_tracking' if p.updated else 'online_prediction',
                p.reason, t, p.source_t, p.information_t, p.valid_until_t, p.variance,
                p.evidence + ('consumer:integrated_B/' + consumption,))

        br_channel = bias_channel(br, 'gyro_bias_and_corrected_gyro_output')
        ax_channel = bias_channel(ax, 'ax_bias_and_corrected_longitudinal_acceleration_output')
        qualified = False
        reason = producer.reason
        if point.available and producer.state is not None and producer.covariance is not None:
            x, p = np.asarray(producer.state), np.asarray(producer.covariance)
            if (np.isfinite(x).all() and np.isfinite(p).all() and np.linalg.eigvalsh(p).min() >= -1e-9
                    and abs(x[2]) < 9.81):
                def channel(value, variance, cap):
                    quality = ('model_estimate' if point.updated else 'prediction_only')
                    if variance > cap:
                        quality = 'degraded_uncertainty'
                    return SimulationChannel(float(value), quality, 'integrated_joint_nominal_bicycle_posterior',
                        t, point.source_t, point.information_t, point.valid_until_t, float(variance),
                        point.evidence + ('consumer:M3_uses_same_joint_state_and_covariance;no_bias_refusion',))
                vy = channel(x[0], p[0, 0], self.settings.ekf.variance_caps[0])
                yaw = channel(x[1], p[1, 1], self.settings.ekf.variance_caps[1])
                # Speed is an augmented held-noise state, so beta keeps its cross terms.
                speed = raw.ego.v.value - x[8]
                jac = np.zeros(10)
                jac[0], jac[8] = speed / (speed ** 2 + x[0] ** 2), x[0] / (speed ** 2 + x[0] ** 2)
                beta = channel(atan2(x[0], speed), jac @ p @ jac, .12 ** 2)
                gravity = channel(x[2], p[2, 2], .15 ** 2)
                bank = channel(asin(x[2] / 9.81), p[2, 2] / (9.81 ** 2 - x[2] ** 2), (.15 / 9.81) ** 2)
                bay = bias_channel(point, 'b_ay_owned_by_joint_M3_state')
                variance, cc = ay_correction_bound(self.evidence.ay_sigma_mps2 ** 2, p)
                q = 'model_estimate' if variance <= .15 ** 2 else 'degraded_uncertainty'
                ay = SimulationChannel(float(raw.ay.value - x[2] - x[3]), q,
                    'AY_raw-minus-joint_gravity-minus-online_bay;unknown_raw_state_correlation_bounded',
                    t, raw.ay.source_t, point.information_t,
                    min(point.valid_until_t, raw.ay.source_t + .03), variance,
                    point.evidence + ('2_blockdiag_covariance_upper_bound;not_independent_correction_measurement',))
                qualified = all(v.quality != 'degraded_uncertainty' for v in (vy, yaw, gravity))
                reason = 'integrated_joint_state_tracking' if qualified else 'integrated_joint_state_high_uncertainty'
        gyro_corr = self._corrected_sensor(raw.ego.r, br_channel,
            self.evidence.sensors.gyro_sigma_radps ** 2, t, 'gyro')
        ax_corr = empty('AX_correction_requires_bias_and_ECU_grade')
        if ax_channel.available and grade.available and raw.ax.valid and raw.ax.value is not None:
            # Unknown shared-source correlations: three-block covariance bound.
            variance = 3 * (self.evidence.sensors.ax_sigma_mps2 ** 2 + ax_channel.variance
                            + (9.81 * cos(grade.value)) ** 2 * grade.variance)
            ax_corr = SimulationChannel(raw.ax.value - ax_channel.value - 9.81 * sin(grade.value),
                'model_estimate', 'AX_raw-minus-online_bax-minus-ECU_grade_gravity;correlation_upper_bound',
                t, raw.ax.source_t, min(ax_channel.information_t, grade.information_t),
                min(ax_channel.valid_until_t, grade.valid_until_t, raw.ax.source_t + .03), variance,
                ax_channel.evidence + grade.evidence + ('three_block_unknown_correlation_upper_bound',))
        native = JointNative(qualified, reason, producer.state, producer.covariance)
        return IntegratedResult(frame_id=raw.frame_id, m3_epoch=sample.m3_epoch, clock_id=clock_id,
            coordinate_contract=raw.coordinate_contract, t=t, vy=vy, beta=beta, yaw=yaw, bank=bank,
            grade=grade, gravity=gravity, yaw_bias=br_channel, ax_bias=ax_channel, ay_bias=bay, ay_corr=ay,
            correction_covariance=cc, calibration_id=None, ax_calibration=None, native=native,
            parameter_version=parameters.version, assumptions=('conditional_nominal_Cf_Cr_Iz',
                'reviewed_M10_wheel_noise_law', 'bank_only_IMU_projection', 'ECU_filtered_grade',
                'same_joint_state_not_external_bias_fusion', 'conditional_uncertainty'),
            gyro_corr=gyro_corr, ax_corr=ax_corr, bias_producer=producer)

    @staticmethod
    def _corrected_sensor(signal, bias, noise_variance, t, name):
        if (not bias.available or not signal.valid or signal.value is None or signal.source_t is None
                or not isfinite(signal.value) or not 0 <= t - signal.source_t <= .03 + 1e-9):
            return unavailable(t, name + '_correction_input_unavailable')
        return SimulationChannel(signal.value - bias.value, 'model_estimate',
            name + '_raw-minus-online_bias;monitor_not_independent_M3_aid', t, signal.source_t,
            bias.information_t, min(bias.valid_until_t, signal.source_t + .03),
            2 * (noise_variance + bias.variance), bias.evidence + ('two_block_correlation_upper_bound',))


class IntegratedSession:
    _backend_type = IntegratedStateBackend

    def __init__(self, settings, first_sample, *, clock_id, end_t, profile=IntegratedProfile()):
        if first_sample.raw.t != 0. or not isfinite(end_t) or end_t < 0:
            raise ValueError('integrated session requires original t0 and finite acquisition horizon')
        self.clock_id, self.profile, self.end_t = clock_id, profile, end_t
        self.binding = SensorBinding.from_sample(first_sample, clock_id)
        sensors = BiasPilotEvidence(self.binding, 0., end_t,
            'acquisition:reviewed-M10-independent-source-noise-and-wheel-law',
            steering_ratio=settings.nominal.steering_ratio, speed_sigma_mps=profile.speed_std_kmh / 3.6,
            wheel_sigma_mps=profile.speed_std_kmh / 3.6, gyro_sigma_radps=radians(profile.gyro_std_degs),
            ax_sigma_mps2=profile.ax_std_mps2, slope_sigma_pct=profile.slope_std_pct)
        evidence = AyModelEvidence(sensors, nominal_signature(settings.nominal), 0., end_t,
            'acquisition:conditional-offline-nominal-Cf-Cr-Iz-bank-only-projection',
            ay_sigma_mps2=profile.ay_std_mps2)
        slope = ScalarNoiseEvidence(self.binding, 'road_slope_pct', profile.slope_std_pct ** 2,
            0., end_t, 'white_distinct_source_times', 'declared-A:ECU-slope-error-specification')
        p = settings.nominal
        self.parameters = ParameterSnapshot(first_sample.raw.frame_id, first_sample.m3_epoch,
            clock_id, 'M6.nominal_only', 0, first_sample.raw.frame_id.cycle_id,
            (p.cf_n_per_rad / p.mass_kg, p.cr_n_per_rad / p.mass_kg), p.inertia_kgm2 / p.mass_kg,
            0., end_t, 'nominal_readonly_no_M5_M6')
        self.backend = self._backend_type(settings, evidence, slope)

    def step(self, sample, road_slope):
        if SensorBinding.from_sample(sample, self.clock_id) != self.binding or sample.raw.t > self.end_t:
            raise ValueError('new identity/acquisition horizon requires a new integrated session')
        if sample.m3_epoch > self.parameters.m3_epoch:
            self.parameters = replace(self.parameters, frame_id=sample.raw.frame_id, m3_epoch=sample.m3_epoch,
                effective_cycle=sample.raw.frame_id.cycle_id, information_t=sample.raw.t)
        return self.backend.step(sample, road_slope=road_slope, clock_id=self.clock_id, parameters=self.parameters)
