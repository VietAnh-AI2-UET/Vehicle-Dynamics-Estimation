"""Explicit simulation acquisition profile and read-only serial session.

No files, GT, simulator, benchmark, M5 or M6. Numerical estimates do not
authorize adaptation. The caller supplies measured/nominal parameters.
"""
from dataclasses import dataclass,replace
from math import isfinite,radians

from .backend_contract import ParameterSnapshot
from .bank_aware_m3 import GravityProjectionEvidence,ImuNoiseEvidence
from .force_balance_m3 import RearForceEvidence
from .lateral_calibration import LevelPadEvidence,SensorBinding
from .simulation_estimates import ScalarNoiseEvidence,SimulationStateBackend
from .state_b_robustness import StartupNoiseContract


@dataclass(frozen=True)
class SimulationProfile:
    imu_rate_hz: int=100
    level_startup_declared: bool=True
    level_acquisition_until_s: float=4.5
    bias_lifetime_s: float=120.
    speed_std_kmh: float=.1
    gyro_std_degs: float=.05
    ay_std_mps2: float=.05
    ax_std_mps2: float=.05
    slope_std_pct: float=.5

    def __post_init__(self):
        if type(self.imu_rate_hz) is not int or self.imu_rate_hz not in (50,100):raise ValueError('simulation IMU rate must be50or100Hz')
        if type(self.level_startup_declared) is not bool:raise ValueError('explicit level-start declaration required')
        if any(not isfinite(v) or v<=0 for k,v in vars(self).items() if k not in ('imu_rate_hz','level_startup_declared')):
            raise ValueError('finite positive simulation profile required')


class SimulationSession:
    def __init__(self,settings,first_sample,*,clock_id,end_t,profile=SimulationProfile()):
        if first_sample.raw.t!=0. or not isfinite(end_t) or end_t<first_sample.raw.t:
            raise ValueError('simulation session requires original t0 and finite acquisition horizon')
        self.settings,self.profile,self.clock_id,self.end_t=settings,profile,clock_id,end_t
        self.binding=SensorBinding.from_sample(first_sample,clock_id)
        b=self.binding;p=settings.nominal;until=end_t
        speed=StartupNoiseContract(b,0.,until,profile.speed_std_kmh/3.6,profile.speed_std_kmh/3.6,0.,'declared-A:white-speed-noise')
        level=LevelPadEvidence(b,'acquisition:designated-level-startup',0.,0.,profile.level_acquisition_until_s,
            min(until,profile.bias_lifetime_s),profile.level_startup_declared,'acquisition-plan:independently-designated-level-pad')
        imu=ImuNoiseEvidence(b,0.,until,radians(profile.gyro_std_degs)**2,profile.ay_std_mps2**2,0.,
            'white_distinct_source_times','reviewed-A:declared-IMU-noise')
        projection=GravityProjectionEvidence(b,0.,until,'bank_only_specific_force_matches_lateral_force_gravity',True,
            'reviewed-A:vehicle-and-IMU-bank-only-force-law')
        rear=RearForceEvidence(b,0.,until,(p.mass_kg,p.inertia_kgm2,p.lf_m,p.lr_m,p.cr_n_per_rad),.05,
            'rear-linear-force_front-resultant-at-lf',True,'declared-nominal-rear-applicability:conditional-axle-force-balance')
        self.ax_noise=ScalarNoiseEvidence(b,'ax',profile.ax_std_mps2**2,0.,until,
            'white_distinct_source_times','declared-A:AX-noise-specification')
        self.slope_noise=ScalarNoiseEvidence(b,'road_slope_pct',profile.slope_std_pct**2,0.,until,
            'white_distinct_source_times','declared-A:ECU-slope-error-specification')
        self.evidence=dict(level_evidence=level,imu_noise=imu,projection=projection,rear_model=rear)
        self.backend=SimulationStateBackend(settings,speed)
        self.parameters=ParameterSnapshot(first_sample.raw.frame_id,first_sample.m3_epoch,clock_id,'M6.nominal_only',0,
            first_sample.raw.frame_id.cycle_id,(p.cf_n_per_rad/p.mass_kg,p.cr_n_per_rad/p.mass_kg),
            p.inertia_kgm2/p.mass_kg,first_sample.raw.t,until,'nominal_readonly_no_M5_M6')

    def step(self,sample,road_slope):
        if SensorBinding.from_sample(sample,self.clock_id)!=self.binding or sample.raw.t>self.end_t:
            raise ValueError('new physical identity/acquisition horizon needs a new simulation session')
        if sample.m3_epoch!=self.parameters.m3_epoch:
            self.parameters=replace(self.parameters,frame_id=sample.raw.frame_id,m3_epoch=sample.m3_epoch,
                effective_cycle=sample.raw.frame_id.cycle_id,information_t=sample.raw.t)
        return self.backend.step(sample,road_slope=road_slope,clock_id=self.clock_id,parameters=self.parameters,
            ax_noise=self.ax_noise,slope_noise=self.slope_noise,**self.evidence)
