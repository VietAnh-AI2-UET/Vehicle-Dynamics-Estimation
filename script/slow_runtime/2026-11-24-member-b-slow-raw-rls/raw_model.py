"""Windowed recursive least squares using raw force and yaw, without a B slip regressor."""

from collections import Counter, deque
from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Window:
    first: int
    end: int
    oldest: int
    phi: np.ndarray
    response: np.ndarray
    independent: np.ndarray


def trapezoids(samples):
    return .5*(samples[:-1]+samples[1:])


def design(samples, dt, block, lf, lr, rho):
    """Eliminate the unknown initial vy using centered integrated axle equations."""
    v, delta, gravity, r, force = samples.T
    # vy(t)=vy(0)+integral(Fy/m - gravity - v*r). No lateral state goes into this design.
    velocity_change = np.r_[0., np.cumsum(trapezoids(force-gravity-v*r))*dt]
    # The linear tyre equations multiply slip by v. v dr is integrated by parts.
    moment = (np.diff(v*r)-trapezoids(r)*np.diff(v))/dt
    components = np.column_stack((trapezoids(v*delta-velocity_change-lf*r),
                                  trapezoids(-velocity_change+lr*r), trapezoids(v*force), moment))
    blocks = components.reshape(-1,block,4).mean(axis=1)
    # The starting lateral velocity cancels from each axle when the block averages are centered.
    front, rear, force, moment = (blocks-blocks.mean(axis=0)).T
    yaw = moment/(lf+lr)
    response = np.column_stack((lr/(lf+lr)*force, lf/(lf+lr)*force))
    phi = np.zeros((len(response),2,2 if rho is not None else 3))
    phi[:,0,0] = front
    phi[:,1,1] = rear
    if rho is None:
        phi[:,0,2],phi[:,1,2] = -yaw,yaw
    else:
        response[:,0] += rho*yaw
        response[:,1] -= rho*yaw
    return phi.reshape(-1,phi.shape[-1]),response.ravel()


def bounded(value, rules):
    lo,hi = rules['stiffness_bounds']
    if not np.isfinite(value).all() or not np.all((lo<=value[:2]) & (value[:2]<=hi)):
        return False
    return len(value)==2 or rules['inertia_bounds'][0]<=value[2]<=rules['inertia_bounds'][1]


def fit(phi, response, rules):
    amplitude = np.sqrt(np.mean(phi*phi,axis=0))
    if min(amplitude[:2]) < rules['min_slip_speed_rms_mps'] or np.any(amplitude<=0):
        return None, 'unexcited_axle'
    scaled = phi/amplitude
    estimated,_,rank,singular = np.linalg.lstsq(scaled,response,rcond=None)
    if rank != phi.shape[1] or singular[-1]/singular[0]<rules['minimum_column_singular_ratio']:
        return None, 'ill_conditioned_window'
    theta = estimated/amplitude
    return (theta,'window_fit') if bounded(theta,rules) else (None,'window_bounds')


def compatible(a,b,rules):
    agreement = np.all(abs(a[:2]-b[:2]) <= rules['confirm_stiffness_agreement_fraction']*np.minimum(a[:2],b[:2]))
    return agreement and (len(a)==2 or abs(a[2]-b[2]) <= rules['confirm_inertia_agreement_m2'])


def recursive(theta, covariance, phi, response, forgetting, sigma):
    """One forgetting step per accepted pair. Group correlations make P conditional."""
    information = forgetting*np.linalg.inv(covariance)+(phi.T@phi)/(sigma*sigma)
    posterior = np.linalg.inv(information)
    posterior = (posterior+posterior.T)/2
    np.linalg.cholesky(posterior)
    return theta+posterior@(phi.T@(response-phi@theta))/(sigma*sigma),posterior


class Learner:
    def __init__(self, initial, forgetting, rules, window_ticks, max_gap_ticks):
        self.initial = np.asarray(initial,dtype=float)
        self.initial_covariance = np.diag([400.,400.,.25**2][:len(initial)])
        self.forgetting,self.rules = forgetting,rules
        self.window_ticks,self.max_gap_ticks = window_ticks,max_gap_ticks
        self.candidates = deque()
        self.reasons = Counter()
        self.identity = None
        self.version = 0
        self.last_end = -1
        self.theta,self.covariance = self.initial,self.initial_covariance

    def step(self, stamp, identity, gate, window, scheduled, source_valid):
        if identity!=self.identity:
            self.identity = identity
            self.candidates.clear()
            self.last_end = -1
            self.theta,self.covariance = self.initial,self.initial_covariance
        if not source_valid:
            self.candidates.clear()
        while self.candidates and stamp-self.candidates[0].end>self.window_ticks+self.max_gap_ticks:
            self.candidates.popleft()

        def note(reason, proposal=None):
            self.reasons[reason] += 1
            return reason, proposal

        proof = None
        if window is not None:
            # The newest completed first window must be wholly disjoint from this check.
            proof = next((p for p in reversed(self.candidates) if p.end<window.oldest),None)
            if scheduled and window.oldest>self.last_end:
                self.candidates.append(window)
        if not gate:
            return note('M5_closed')
        if window is None:
            return note('qualification_or_window')
        if proof is None:
            return note('no_disjoint_window')
        if not compatible(proof.independent,window.independent,self.rules):
            return note('disjoint_fit_disagreement')
        phi = np.concatenate((proof.phi,window.phi))
        y = np.concatenate((proof.response,window.response))
        try:
            value,cov = recursive(self.theta,self.covariance,phi,y,self.forgetting,self.rules['axle_force_speed_noise'])
        except np.linalg.LinAlgError:
            return note('invalid_covariance')
        if (not bounded(value,self.rules) or not compatible(value,proof.independent,self.rules)
                or not compatible(value,window.independent,self.rules)):
            return note('recursive_fit_disagreement')
        assert self.last_end < proof.oldest <= proof.first <= proof.end < window.oldest <= window.first <= window.end == stamp
        self.last_end = stamp
        self.candidates.clear()
        self.theta,self.covariance = value,cov
        self.version += 1
        return note('updated',(proof,window))
