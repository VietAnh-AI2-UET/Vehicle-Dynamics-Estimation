"""Collect the frozen ego-only research biases beside, without feeding, M3.

Selecting this UI mode declares the reviewed M10 acquisition assumptions.
No reference files or simulator imports are used here. Runtime implementations
are exact copies of the validated research sources, not imports from data/.
"""
from dataclasses import asdict

import numpy as np

from vde.ay_bias_pilot import AyBiasPilot, AyModelEvidence, nominal_signature
from vde.lateral_calibration import SensorBinding
from vde.online_bias_pilot import BiasPilotEvidence


class BiasComparison:
    def __init__(self, settings, first_sample, clock_id, end_t):
        sensors = BiasPilotEvidence(
            SensorBinding.from_sample(first_sample, clock_id), first_sample.raw.t, end_t,
            'acquisition:reviewed-M10-independent-source-noise-and-wheel-law',
            steering_ratio=settings.nominal.steering_ratio)
        self.evidence = AyModelEvidence(sensors, nominal_signature(settings.nominal),
            first_sample.raw.t, end_t,
            'acquisition:conditional-offline-nominal-Cf-Cr-Iz-bank-only-projection')
        self.pilot = AyBiasPilot(settings, self.evidence)
        self.points = {key: [] for key in ('b_r', 'b_ax', 'b_ay')}
        self.identity = []
        self.input_sources = {key: [] for key in ('ax', 'ay', 'gyro', 'speed', 'wheel', 'steer')}
        self.last = None

    def step(self, sample, slope, clock_id, parameters):
        result = self.pilot.step(sample, road_slope=slope, clock_id=clock_id, parameters=parameters)
        assert result.m6_locked and result.m6_updates == 0
        assert not result.applied_to_m3 and not result.learning_allowed
        self.last = result
        for key, point in zip(self.points, (result.accepted_biases.yaw_bias,
                result.accepted_biases.ax_bias, result.ay_bias)):
            self.points[key].append(point)
        self.identity.append((sample.raw.frame_id, sample.m3_epoch, sample.raw.t, clock_id))
        raw = sample.raw
        for key, signal in zip(self.input_sources, (raw.ax, raw.ay, raw.ego.r,
                raw.ego.v, raw.ego.wheels[0], sample.steering_wheel_angle)):
            self.input_sources[key].append(signal.source_t)

    def collected(self):
        return dict(values={key: np.array([np.nan if p.value is None else p.value for p in points])
                            for key, points in self.points.items()},
                    points=self.points, identity=self.identity, input_sources=self.input_sources,
                    last_packet=asdict(self.last), evidence=asdict(self.evidence))
