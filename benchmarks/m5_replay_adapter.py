"""Compatibility exports for the existing research/replay API."""

from vde.excitation_adapter import AdapterResult, DeclaredLateralCorrection, M5ReplayOutcome
from vde.excitation_adapter import M5ReplayAdapter as _Adapter, M5ReplayRunner as _Runner


class M5ReplayAdapter(_Adapter):
    def __init__(self, nominal, temporal, richness, *, allow_test_ay_correction=False):
        super().__init__(nominal, temporal, richness,
                         allow_declared_ay_correction=allow_test_ay_correction)


class M5ReplayRunner(_Runner):
    def __init__(self, settings, temporal, richness, *, allow_test_ay_correction=False):
        super().__init__(settings, temporal, richness,
                         allow_declared_ay_correction=allow_test_ay_correction)
