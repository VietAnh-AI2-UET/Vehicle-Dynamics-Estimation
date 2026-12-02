"""Extended Kalman filter that learns k, i_s and delta_off from yaw rate, one sample at a time.

State ``x = [vy, r, k, i_s, delta_off]``.

- ``vy``, ``r`` follow the linear bicycle model of offline (a)
  (``nominal/bicycle.derivatives``) with ``Cf = k·Cf0``, ``Cr = k·Cr0`` and
  road wheel angle ``delta = (delta_sw − delta_off) / i_s``.
- ``k``, ``i_s``, ``delta_off`` are random walks with small process noise.
- Measurement: yaw rate (always); lateral acceleration (optional).
- The yaw-rate sensor offset ``b_r`` is not a filter state: it is averaged
  while the car stands still and subtracted (optionally given from M2 instead).
  Left in, it looks exactly like a steering offset and ends up in ``delta_off``.
- ``k`` and ``i_s`` learn only while cornering (``|a_y| ≥ ay_min_shape``);
  on straight road only ``delta_off`` learns. Their gain is set to zero
  otherwise, so straight-road disturbances (e.g. road bank) cannot drag them.

Strictly causal: ``step`` only sees the current sample. Plain arrays and
loops, so it ports to C.
"""

from dataclasses import dataclass

import numpy as np

from ...nominal.bicycle import V_MIN, BicycleParams, derivatives, lateral_acceleration
from ..common.limits import clamp
from .config import NominalOnlineConfig
from .prior import NominalPrior

VY, R, K, I_S, D_OFF = range(5)
N = 5


@dataclass
class StepOutput:
    """What one sample produced.

    Attributes:
        r_pred: Yaw rate the model predicted for this sample, before the update, in rad/s.
        gated: True when learning was off for this sample (too slow, or |a_y| too high).
        shape_learn: True when k and i_s were allowed to learn (cornering enough).
    """

    r_pred: float
    gated: bool
    shape_learn: bool


class CarEkf:
    """The filter. Create once per drive; call ``start_segment`` at each new segment, then ``step`` per sample."""

    def __init__(self, prior: NominalPrior, config: NominalOnlineConfig, yaw_bias: float | None = None):
        """Starts at ``k = 1``, ``i_s = i_s0``, ``delta_off = 0``.

        Args:
            prior: Fixed values and start values.
            config: Tuning.
            yaw_bias: Known yaw-rate sensor offset in rad/s (e.g. from M2), or None.
                Standstill averaging, when enabled, refines it.
        """
        self.prior = prior
        self.cfg = config
        self.x = np.array([0.0, 0.0, 1.0, prior.i_s0, 0.0])
        self.P = np.diag([
            config.p0_vy**2, config.p0_r**2, config.p0_k**2,
            (config.p0_i_s * prior.i_s0) ** 2, config.p0_delta_off**2,
        ])
        self.Q_rate = np.array([config.q_vy, config.q_r, config.q_k, config.q_i_s, config.q_delta_off]) ** 2
        self.i_s_lo = prior.i_s0 * (1.0 - config.i_s_band)
        self.i_s_hi = prior.i_s0 * (1.0 + config.i_s_band)
        self._prev: tuple[float, float, float] | None = None  # (t, delta_sw, v) of the last sample
        self._frozen: tuple[int, ...] = ()
        self.b_r = 0.0 if yaw_bias is None else yaw_bias
        self._stand_sum, self._stand_n = 0.0, 0
        if yaw_bias is not None:  # count a given value as one second of standstill
            self._stand_sum, self._stand_n = yaw_bias * 100, 100

    def start_segment(self) -> None:
        """Forgets the motion state at a segment boundary; keeps the learned parameters."""
        self._prev = None

    def step(self, t: float, delta_sw: float, v: float, r_meas: float, a_y_meas: float) -> StepOutput:
        """Processes one sample: predict from the last sample, then learn from this one if allowed.

        Args:
            t: Time in s.
            delta_sw: Steering wheel angle in rad.
            v: Speed in m/s.
            r_meas: Measured yaw rate in rad/s.
            a_y_meas: Measured lateral acceleration in m/s².

        Returns:
            Predicted yaw rate (bias removed) and the gate flags.
        """
        if self.cfg.yaw_bias_from_standstill and abs(v) < self.cfg.standstill_v:
            self._stand_sum += r_meas
            self._stand_n += 1
            self.b_r = self._stand_sum / self._stand_n
        r_meas = r_meas - self.b_r
        gated = v < self.cfg.v_min or abs(a_y_meas) > self.cfg.ay_max
        shape = not gated and abs(a_y_meas) >= self.cfg.ay_min_shape
        if self._prev is None or v < self.cfg.v_min:
            self._reset_motion(r_meas)
            r_pred = r_meas
        else:
            t0, d0, v0 = self._prev
            self._predict(d0, v0, delta_sw, v, t - t0, learn=not gated, shape=shape)
            r_pred = float(self.x[R])
        if not gated:
            self._update(delta_sw, v, r_meas, a_y_meas, shape)
        self._prev = (t, delta_sw, v)
        return StepOutput(r_pred=r_pred, gated=gated, shape_learn=shape)

    @property
    def std(self) -> np.ndarray:
        """Standard deviation of every state."""
        return np.sqrt(np.maximum(np.diag(self.P), 0.0))

    def params(self) -> BicycleParams:
        """Bicycle parameters for the current estimate."""
        p, k = self.prior, float(self.x[K])
        return BicycleParams(m=p.m, Iz=p.Iz, lf=p.lf, lr=p.lr, Cf=k * p.Cf0, Cr=k * p.Cr0, steering_ratio=float(self.x[I_S]))

    def _reset_motion(self, r_meas: float) -> None:
        """Sets ``vy = 0``, ``r = r_meas`` and their start uncertainty; clears their links to the parameters."""
        self.x[VY], self.x[R] = 0.0, r_meas
        self.P[VY, :] = self.P[:, VY] = 0.0
        self.P[R, :] = self.P[:, R] = 0.0
        self.P[VY, VY], self.P[R, R] = self.cfg.p0_vy**2, self.cfg.p0_r**2

    def _predict(self, sw0: float, v0: float, sw1: float, v1: float, dt: float, learn: bool, shape: bool) -> None:
        """Moves the state ``dt`` ahead and grows the uncertainty.

        One RK4 step on the bicycle model with steering and speed linearly
        interpolated between the last sample and this one, exactly as
        ``nominal/bicycle.simulate`` does. Both samples are already known, so
        this is still causal. Holding the last steering value instead would
        add half a sample of lag, which the filter wrongly absorbs into ``k``
        (about +6 % on synthetic data).

        With ``learn=False`` the parameters get no process noise, so they and their
        uncertainty stay exactly as they are; ``shape=False`` does the same for k and i_s only.
        """
        params = self.params()
        d_off, i_s = self.x[D_OFF], self.x[I_S]
        d0, d1 = (sw0 - d_off) / i_s, (sw1 - d_off) / i_s
        dm, vm = 0.5 * (d0 + d1), 0.5 * (v0 + v1)
        vy, r = float(self.x[VY]), float(self.x[R])
        k1 = derivatives(vy, r, d0, v0, params)
        k2 = derivatives(vy + 0.5 * dt * k1[0], r + 0.5 * dt * k1[1], dm, vm, params)
        k3 = derivatives(vy + 0.5 * dt * k2[0], r + 0.5 * dt * k2[1], dm, vm, params)
        k4 = derivatives(vy + dt * k3[0], r + dt * k3[1], d1, v1, params)
        A = jacobian(self.x, 0.5 * (sw0 + sw1), vm, self.prior)
        F = np.eye(N) + A * dt
        self.x[VY] = vy + dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        self.x[R] = r + dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        q = self.Q_rate * dt
        if not learn:
            q[K:] = 0.0
        if not shape:
            q[K] = q[I_S] = 0.0
        self.P = F @ self.P @ F.T + np.diag(q)

    def _update(self, delta_sw: float, v: float, r_meas: float, a_y_meas: float, shape: bool) -> None:
        """Corrects the state with the yaw rate (and lateral acceleration if enabled), then clamps the parameters.

        With ``shape=False`` the gain on k and i_s is zero, so they do not move.
        """
        self._frozen = () if shape else (K, I_S)
        self._scalar_update(r_meas - self.x[R], _unit(R), self.cfg.sigma_r**2)
        if self.cfg.use_ay:
            delta = (delta_sw - self.x[D_OFF]) / self.x[I_S]
            a_pred = lateral_acceleration(self.x[VY], self.x[R], delta, v, self.params())
            H = ay_jacobian(self.x, delta_sw, v, self.prior)
            self._scalar_update(a_y_meas - a_pred, H, self.cfg.sigma_ay**2)
        self.x[K] = clamp(self.x[K], self.cfg.k_min, self.cfg.k_max)
        self.x[I_S] = clamp(self.x[I_S], self.i_s_lo, self.i_s_hi)
        self.x[D_OFF] = clamp(self.x[D_OFF], -self.cfg.delta_off_max, self.cfg.delta_off_max)

    def _scalar_update(self, innovation: float, H: np.ndarray, R_var: float) -> None:
        """One scalar Kalman update. Joseph form keeps P valid even with frozen (zeroed) gains."""
        PH = self.P @ H
        S = float(H @ PH) + R_var
        Kg = PH / S
        for i in self._frozen:
            Kg[i] = 0.0
        self.x = self.x + Kg * innovation
        IKH = np.eye(N) - np.outer(Kg, H)
        self.P = IKH @ self.P @ IKH.T + R_var * np.outer(Kg, Kg)


def jacobian(x: np.ndarray, delta_sw: float, v: float, prior: NominalPrior) -> np.ndarray:
    """Continuous-time Jacobian ``∂ẋ/∂x`` of the model, analytic.

    Args:
        x: State ``[vy, r, k, i_s, delta_off]``.
        delta_sw: Steering wheel angle in rad.
        v: Speed in m/s (``V_MIN`` used below it, as in the bicycle model).
        prior: Fixed values.

    Returns:
        5×5 matrix.
    """
    dF = _force_partials(x, delta_sw, v, prior)
    m, Iz, lf, lr = prior.m, prior.Iz, prior.lf, prior.lr
    A = np.zeros((N, N))
    for j in range(N):
        dFyf, dFyr = dF[0][j], dF[1][j]
        A[VY, j] = (dFyf + dFyr) / m
        A[R, j] = (lf * dFyf - lr * dFyr) / Iz
    A[VY, R] -= max(v, V_MIN)
    return A


def ay_jacobian(x: np.ndarray, delta_sw: float, v: float, prior: NominalPrior) -> np.ndarray:
    """Jacobian of the lateral acceleration ``(Fyf + Fyr) / m`` w.r.t. the state."""
    dF = _force_partials(x, delta_sw, v, prior)
    return (np.array(dF[0]) + np.array(dF[1])) / prior.m


def _force_partials(x: np.ndarray, delta_sw: float, v: float, prior: NominalPrior) -> tuple[list[float], list[float]]:
    """Partial derivatives of the front and rear axle forces w.r.t. each state."""
    vy, r, k, i_s, d_off = (float(s) for s in x)
    v = max(v, V_MIN)
    Cf, Cr = k * prior.Cf0, k * prior.Cr0
    delta = (delta_sw - d_off) / i_s
    alpha_f = delta - (vy + prior.lf * r) / v
    alpha_r = -(vy - prior.lr * r) / v
    dFyf = [-Cf / v, -Cf * prior.lf / v, prior.Cf0 * alpha_f, -Cf * delta / i_s, -Cf / i_s]
    dFyr = [-Cr / v, Cr * prior.lr / v, prior.Cr0 * alpha_r, 0.0, 0.0]
    return dFyf, dFyr


def _unit(i: int) -> np.ndarray:
    """Row vector that picks state ``i``."""
    h = np.zeros(N)
    h[i] = 1.0
    return h
