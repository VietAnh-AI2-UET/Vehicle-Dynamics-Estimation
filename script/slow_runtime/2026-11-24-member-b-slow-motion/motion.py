"""Causal bicycle-model comparison using one sequence of sealed M6 arrivals."""

from dataclasses import dataclass
import numpy as np


MODES = ('nominal','learned','rho_only','learned_rho')
CHANNELS = ('r','vy','ay_corr')


@dataclass(frozen=True)
class Accepted:
    tick: int
    version: int
    identity: tuple
    cf_m: float
    cr_m: float
    rho: float


class Motion:
    def __init__(self, nominal, dt):
        self.dt = dt
        self.lf, self.lr = nominal.lf_m, nominal.lr_m
        self.original = (nominal.cf_n_per_rad/nominal.mass_kg,nominal.cr_n_per_rad/nominal.mass_kg,
                         nominal.inertia_kgm2/nominal.mass_kg)
        self.identity = None
        self.accepted = None
        self.state = None
        self.start = None
        self._parameters()

    def bind(self, identity):
        if self.identity != identity:
            self.identity = identity
            self.accepted = None
            self.reset()
            self._parameters()

    def reset(self):
        self.state = None
        self.start = None

    def receive(self, value, tick):
        assert value.tick==tick and value.identity==self.identity
        assert self.accepted is None or self.accepted.tick<tick
        assert np.isfinite([value.cf_m,value.cr_m,value.rho]).all()
        assert min(value.cf_m,value.cr_m,value.rho)>0
        self.accepted = value
        self._parameters()

    def _parameters(self):
        cf,cr,rho = self.original
        value = self.accepted
        adjusted = (value.cf_m,value.cr_m,value.rho) if value else self.original
        a,b,c = adjusted
        # The fixed-inertia learned arm is the primary comparison.
        self.cf,self.cr,self.rho = np.array([(cf,cr,rho),(a,b,rho),(cf,cr,c),adjusted]).T

    def output(self, tick, steer, speed, gravity, initial):
        assert self.accepted is None or self.accepted.tick<tick
        if self.state is None:
            self.state = np.repeat(np.asarray(initial,dtype=float)[None,:],len(MODES),axis=0)
            self.start = tick
        fy, _ = self._axles(self.state,steer,speed)
        return np.column_stack((self.state[:,1],self.state[:,0],fy-gravity))

    def _axles(self, state, steer, speed):
        vy,r = state.T
        f_f = self.cf*(steer-(vy+self.lf*r)/speed)
        f_r = self.cr*(-vy+self.lr*r)/speed
        return f_f+f_r,self.lf*f_f-self.lr*f_r

    def advance(self, steer, speed, gravity):
        def derivative(state):
            force,moment = self._axles(state,steer,speed)
            return np.column_stack((force-speed*state[:,1]-gravity,moment/self.rho))

        dt = self.dt
        k1 = derivative(self.state)
        k2 = derivative(self.state+.5*dt*k1)
        k3 = derivative(self.state+.5*dt*k2)
        k4 = derivative(self.state+dt*k3)
        self.state += (dt/6)*(k1+2*k2+2*k3+k4)
        assert np.isfinite(self.state).all()
