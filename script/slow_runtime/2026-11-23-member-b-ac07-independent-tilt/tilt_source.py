"""Causal acquisition and standstill calibration for the separate tilt source."""

from dataclasses import dataclass
import math

import numpy as np

from acquire import prior
from script.sim.vehicle import G


def tick(t):
    return round(t/prior.PERIOD)


@dataclass(frozen=True)
class Tilt:
    source: int
    arrival: int
    expiry: int
    epoch: int
    angle: float
    sigma: float

    @property
    def gravity(self):
        return G*math.sin(self.angle)

    @property
    def variance(self):
        return (G*math.cos(self.angle)*self.sigma)**2


def read_tilt(sensor,config):
    stamps = []
    for row in prior.table(sensor):
        assert row['sensor_clock']==config['camera_clock'] and row['capture_clock']==config['capture_clock']
        original = [float(row[k]) for k in ('source_t','arrive_t','valid_until_t')]
        t,arrival,expiry = map(tick,original)
        assert all(abs(x-i*prior.PERIOD)<1e-9 for x,i in zip(original,(t,arrival,expiry)))
        assert t%tick(config['period_s'])==0 and (not stamps or t>stamps[-1].source)
        assert arrival-t==tick(config['delay_s']) and expiry-t==tick(config['max_age_s'])
        angle,sigma = float(row['angle_rad']),float(row['sigma_rad'])
        assert math.isfinite(angle) and abs(angle)<math.pi/2 and sigma==math.radians(config['angle_sigma_deg'])
        stamps.append(Tilt(t,arrival,expiry,int(row['epoch']),angle,sigma))
    return stamps


@dataclass(frozen=True)
class Calibration:
    bias: float
    variance: float
    first_source: int
    last_source: int
    information: int
    expiry: int
    epoch: int


class TiltJoin:
    def __init__(self, observations, config):
        self.observations = observations
        self.config = config
        self.index = 0
        self.latest = None
        self.calibration = None
        self.still = {}
        self.used = []
        self.epoch = None

    def step(self, frame, epoch, stationary_ay):
        if epoch!=self.epoch:
            self.epoch = epoch
            self.latest = None
            self.calibration = None
            self.still.clear()
            self.used.clear()
        if stationary_ay is not None and self.calibration is None:
            self.still[frame] = stationary_ay
        while self.index<len(self.observations) and self.observations[self.index].arrival<=frame:
            received = self.observations[self.index]
            self.index += 1
            if received.epoch!=epoch or not received.source<=received.arrival<=frame<=received.expiry:
                continue
            self.latest = received
            value = self.still.pop(received.source,None)
            if self.calibration is None and value is not None:
                ay, variance = value
                self.used.append((received.source,ay-received.gravity,variance+received.variance))
                if len(self.used)==self.config['samples']:
                    n = len(self.used)
                    self.calibration = Calibration(float(np.mean([r[1] for r in self.used])),
                        float(sum(r[2] for r in self.used)/n**2),self.used[0][0],self.used[-1][0],
                        frame,frame+tick(self.config['expiry_s']),epoch)
                    self.still.clear()
        current = self.latest
        if current is None:
            return None,self.live_calibration(frame),'missing_tilt'
        if not current.source<=frame<=current.expiry:
            return None,self.live_calibration(frame),'expired_tilt'
        return current,self.live_calibration(frame),'qualified_tilt'

    def live_calibration(self,frame):
        cal = self.calibration
        return cal if cal and cal.epoch==self.epoch and cal.information<=frame<=cal.expiry else None


def stationary_measurement(raw, limit, variance):
    ego = raw['ego']
    now = raw['t']
    speed = ego['v']
    wheels = ego['wheels']
    still = ego['standstill']
    ay = raw['ay']
    if (not still['valid'] or still['value'] is not True or not 0<=now-still['source_t']<=.020000001
            or len(wheels)!=4 or not ay['valid'] or ay['source_t']!=now
            or not math.isfinite(ay['value'])):
        return None
    if any(not sig['valid'] or not 0<=now-sig['source_t']<=.020000001 or not math.isfinite(sig['value'])
           or abs(sig['value'])>limit for sig in (speed,*wheels)):
        return None
    return ay['value'],variance
