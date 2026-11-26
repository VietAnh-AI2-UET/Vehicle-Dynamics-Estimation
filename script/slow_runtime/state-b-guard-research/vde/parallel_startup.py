"""Preserve valid legacy yaw seeds while adding independent noise admission.

Both routes use the SAME original robust yaw quality configuration. Lock the
first valid causal result; no scoring/accuracy-based selection or averaging.
"""
from .bias_removal import YawBiasInitializer
from .state_b_robustness import NoiseAwareYawInitializer,RobustRoadStateEstimator


class ParallelYawInitializer:
    def __init__(self,config,noise):
        self.config,self.noise=config,noise
        self.reset()

    def reset(self,reason='explicit'):
        self._legacy=YawBiasInitializer(self.config)
        self._bounded=NoiseAwareYawInitializer(self.config,self.noise)
        self.selected_authority=None

    def update(self,sample,*,ax=None,ay=None):
        if self.selected_authority=='legacy':return self._legacy.update(sample,ax=ax,ay=ay)
        if self.selected_authority=='noise_bound':return self._bounded.update(sample,ax=ax,ay=ay)
        legacy=self._legacy.update(sample,ax=ax,ay=ay)
        bounded=self._bounded.update(sample,ax=ax,ay=ay)
        if legacy.valid_yaw_bias:
            self.selected_authority='legacy'
            return legacy
        if bounded.valid_yaw_bias:
            self.selected_authority='noise_bound'
        return bounded


class ParallelRobustRoadStateEstimator(RobustRoadStateEstimator):
    def _make_yaw_initializer(self):
        return (ParallelYawInitializer(self._yaw_config,self.noise_contract) if self.startup
                else super()._make_yaw_initializer())
