"""Opt-in research dual EKF: separate evolving state and parameter filters.

State x=[vy,r], parameters theta=[Cf/m,Cr/m], physical SI units.
The shared benchmark M2 supplies corrected gyro; this filter estimates no bias.
No reference or recorded M3 state value enters either dual filter.
"""

from dataclasses import dataclass, replace
from math import atan2
from time import perf_counter_ns

import numpy as np

from vde.bias_removal import _finite_number
from vde.excitation_richness import NominalGeometry, physical_design
from vde.state_estimator import bicycle_dynamics, bicycle_step


@dataclass(frozen=True)
class DualConfig:
    state_initial_variances: tuple[float, float] = (.25, .01)
    state_process_spectral_density: tuple[float, float] = (.0025, 1e-6)
    yaw_variance: float = 1e-8
    yaw_nis_limit: float = 25.
    parameter_process_variances: tuple[float, float] = (.04, .04)
    min_yaw_updates: int = 30
    min_information_span_s: float = .29
    information_max_age_s: float = .05

    def __post_init__(self):
        for name in ("state_initial_variances", "state_process_spectral_density", "parameter_process_variances"):
            values = getattr(self, name)
            if len(values) != 2 or any(not _finite_number(v) or v <= 0 for v in values):
                raise ValueError(f"{name} requires two positive finite values")
        for name in ("yaw_variance", "yaw_nis_limit", "min_information_span_s", "information_max_age_s"):
            if not _finite_number(getattr(self, name)) or getattr(self, name) <= 0:
                raise ValueError(f"invalid {name}")
        if type(self.min_yaw_updates) is not int or self.min_yaw_updates < 3:
            raise ValueError("at least three yaw updates required")


def covariance_ok(p):
    if p.shape != (2, 2) or not np.isfinite(p).all():
        raise ValueError("invalid covariance")
    np.linalg.cholesky(p)


class DualEKF:
    def __init__(self, nominal, parameter_config, config=DualConfig()):
        self.nominal, self.parameter_config, self.config = nominal, parameter_config, config
        self.geometry = NominalGeometry(nominal.lf_m, nominal.lr_m, nominal.inertia_kgm2/nominal.mass_kg)
        self.theta = np.array([nominal.cf_n_per_rad/nominal.mass_kg, nominal.cr_n_per_rad/nominal.mass_kg])
        self.p = np.array(parameter_config.initial_covariance, dtype=float)
        self.x = np.zeros(2)
        self.px = np.diag(config.state_initial_variances)
        self.count = self.state_updates = 0
        self._identity = self._cycle = self._t = self._control = None
        self._first_info = self._info = self._yaw_source = self._parameter_sources = None
        self._failed = False

    def snapshot(self):
        return dict(theta=self.theta.tolist(), covariance=self.p.tolist(), update_count=self.count,
                    state=self.x.tolist(), state_covariance=self.px.tolist(), state_updates=self.state_updates,
                    information_t=self._info)

    def _state_step(self, mapped):
        f, c = mapped.frame, self.config
        self.state_diagnostics = dict(nis=None, yaw_update_used=False)
        inputs = [f.v, f.delta_road, f.r_corr]
        signals = [item.signal if item else None for item in inputs]
        if any(s is None or s.valid is not True or not _finite_number(s.value)
               or not _finite_number(s.source_t) or not 0 <= f.t-s.source_t <= .025 for s in signals):
            self._control = None
            self.state_updates = 0
            self._first_info = None
            return False, "state_input_invalid"
        v, delta, yaw = (float(s.value) for s in signals)
        if v < 3. or v > 35. or abs(delta) > .1 or self._failed:
            self._control = None
            self.state_updates = 0
            self._first_info = None
            return False, "state_unsupported"
        vehicle = replace(self.nominal, cf_n_per_rad=float(self.theta[0]*self.nominal.mass_kg),
                          cr_n_per_rad=float(self.theta[1]*self.nominal.mass_kg))
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                if self._t is not None:
                    dt = f.t-self._t
                    if self._control is not None:
                        state, jac = bicycle_step(np.array([*self.x, 0.]), *self._control, dt, vehicle)
                        self.x = state[:2]
                        self.px = jac[:2, :2] @ self.px @ jac[:2, :2].T
                    self.px += np.diag(c.state_process_spectral_density)*dt
                self._control = (v, delta)
                used = False
                # No prediction tick/held sample grants fresh measurement evidence.
                correction = f.r_corr.correction
                approved = correction is not None and correction.approved is True
                if approved and (self._yaw_source is None or signals[2].source_t > self._yaw_source):
                    self._yaw_source = signals[2].source_t
                    h = np.array([0., 1.])
                    residual = yaw-self.x[1]
                    variance = float(h @ self.px @ h+c.yaw_variance)
                    nis = residual**2/variance
                    self.state_diagnostics["nis"] = nis
                    if nis <= c.yaw_nis_limit:
                        gain = self.px @ h/variance
                        self.x += gain*residual
                        a = np.eye(2)-np.outer(gain, h)
                        self.px = a @ self.px @ a.T+np.outer(gain, gain)*c.yaw_variance
                        if self._info is None or signals[2].source_t-self._info > c.information_max_age_s:
                            self.state_updates = 0
                            self._first_info = None
                        self._info = signals[2].source_t
                        self._first_info = self._info if self._first_info is None else self._first_info
                        self.state_updates += 1
                        used = True
                        self.state_diagnostics["yaw_update_used"] = True
                self.px = (self.px+self.px.T)/2
                covariance_ok(self.px)
                if not np.isfinite(self.x).all():
                    raise ValueError("nonfinite state")
                _, _, (af, ar, ay) = bicycle_dynamics(np.array([*self.x, 0.]), v, delta, vehicle)
                valid = (used and self.state_updates >= c.min_yaw_updates and self._info-self._first_info >= c.min_information_span_s-1e-9
                         and self.px[0, 0] <= .1 and self.px[1, 1] <= .001
                         and max(abs(af), abs(ar)) <= .12 and abs(atan2(self.x[0], v)) <= .12 and abs(ay) <= 4.)
                reason = ("tracking" if valid else "yaw_innovation_rejected" if self.state_diagnostics["nis"] is not None
                          and self.state_diagnostics["nis"] > c.yaw_nis_limit else
                          "yaw_correction_unavailable" if not approved else
                          "held_yaw_predict_only" if not used else "state_warmup_or_envelope")
                return bool(valid), reason
        except (ValueError, FloatingPointError, OverflowError, np.linalg.LinAlgError):
            self._failed = True
            return False, "state_numerical_failure"

    def _parameter_step(self, mapped, obs, state_valid):
        f, d, cfg = mapped.frame, mapped.decision, self.parameter_config
        if d.gate_open is not True:
            return False, "gate_closed"
        if d.observation_added is not True:
            return False, "no_new_m5_observation"
        if not state_valid:
            return False, "own_state_invalid"
        if (d.frame_id != f.frame_id or d.m3_epoch != f.m3_epoch or d.t != f.t or obs is None
                or obs.frame_id != f.frame_id or obs.m3_epoch != f.m3_epoch or obs.t != f.t or mapped.vy is None):
            return False, "observation_identity_invalid"
        signals = [getattr(f, name).signal for name in ("v", "delta_road", "r_corr", "ay_corr")]+[mapped.vy.signal]
        if any(s is None or s.valid is not True or not _finite_number(s.value) or not _finite_number(s.source_t)
               or not 0 <= f.t-s.source_t <= cfg.max_age_s for s in signals+[obs.ay_corr, obs.yaw_accel]):
            return False, "observation_invalid"
        sources = tuple(s.source_t for s in signals)
        if (sources != obs.source_times or obs.ay_corr != f.ay_corr.signal
                or obs.yaw_accel.source_t != obs.ay_corr.source_t or max(sources)-min(sources) > cfg.max_skew_s
                or f.v.signal.value <= cfg.min_speed_mps or self._info != f.r_corr.signal.source_t):
            return False, "observation_misaligned"
        if self._parameter_sources is not None and any(t <= old for t, old in zip(sources, self._parameter_sources)):
            return False, "source_reused"
        self._parameter_sources = sources
        try:
            with np.errstate(over="raise", invalid="raise", divide="raise"):
                # The parameter measurement Jacobian uses THIS filter's current
                # corrected state, never mapped.vy's recorded value.
                phi = physical_design(f.v.signal.value, float(self.x[0]), f.delta_road.signal.value,
                                      float(self.x[1]), self.geometry)
                y = np.array([obs.ay_corr.value, obs.yaw_accel.value])
                prior = self.p+np.diag(self.config.parameter_process_variances)
                noise = np.diag(cfg.measurement_variances)
                gain = np.linalg.solve(noise+phi @ prior @ phi.T, phi @ prior).T
                theta = self.theta+gain @ (y-phi @ self.theta)
                a = np.eye(2)-gain @ phi
                p = a @ prior @ a.T+gain @ noise @ gain.T
                p = (p+p.T)/2
                covariance_ok(p)
                if not np.isfinite(theta).all():
                    raise ValueError("nonfinite parameters")
                if np.any(theta < cfg.lower_bounds) or np.any(theta > cfg.upper_bounds):
                    return False, "candidate_out_of_bounds"
        except (ValueError, FloatingPointError, OverflowError, np.linalg.LinAlgError):
            return False, "parameter_numerical_failure"
        self.theta, self.p = theta, p
        self.count += 1
        return True, "updated"

    def update(self, mapped, observation, measure_time=False):
        f = mapped.frame
        identity = (f.frame_id.session_id, f.frame_id.sensor_epoch, f.m3_epoch)
        before = self.theta.tolist()
        if self._identity is None:
            self._identity = identity
        if (identity != self._identity or (self._cycle is not None and
            (f.frame_id.cycle_id != self._cycle+1 or abs(f.t-self._t-.01) > 1e-9))):
            return dict(self.snapshot(), updated=False, reason="frame_discontinuity", state_valid=False,
                        state_reason="frame_discontinuity", parameters_used_for_state=before,
                        parameter_ms=None, state_ms=None)
        start = perf_counter_ns() if measure_time else 0
        state_valid, state_reason = self._state_step(mapped)
        middle = perf_counter_ns() if measure_time else 0
        updated, reason = self._parameter_step(mapped, observation, state_valid)
        end = perf_counter_ns() if measure_time else 0
        self._t, self._cycle = f.t, f.frame_id.cycle_id
        return dict(self.snapshot(), updated=updated, reason=reason, state_valid=state_valid, state_reason=state_reason,
                    state_diagnostics=self.state_diagnostics,
                    parameters_used_for_state=before, parameter_ms=(end-middle)/1e6 if measure_time else None,
                    state_ms=(middle-start)/1e6 if measure_time else None)
