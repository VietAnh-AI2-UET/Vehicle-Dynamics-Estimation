"""A bounded two-ratio fit on one contiguous window of causal observations."""

import numpy as np
from scipy.linalg import expm
from scipy.optimize import least_squares
from scipy.signal import lfilter


def vehicle_matrices(theta, nominal, speed, dt):
    cf, cr = theta
    lf, lr = nominal.lf_m, nominal.lr_m
    rho = nominal.inertia_kgm2 / nominal.mass_kg
    c = np.array([-(cf + cr) / speed, (-lf * cf + lr * cr) / speed])
    a = np.array([c - [0., speed], [c[1] / rho, -(lf**2 * cf + lr**2 * cr) / (rho * speed)]])
    b = np.array([[cf, -1.], [lf * cf / rho, 0.]])
    discretized = expm(dt * np.block([[a, b], [np.zeros((2, 4))]]))
    return discretized[:2, :2], discretized[:2, 2:], np.array([[0., 1.], c])


def response(theta, nominal, speed, dt, inputs):
    """Use the sampled road-wheel angle at each interval's right endpoint."""
    transition, gain, output = vehicle_matrices(theta, nominal, speed, dt)
    trace = np.trace(transition)
    den = [1., -trace, np.linalg.det(transition)]
    k = transition - trace * np.eye(2)
    scheduled = np.column_stack([np.r_[0., inputs[1:, 0]], np.r_[0., inputs[:-1, 1]]])
    states = np.column_stack([
        sum(lfilter([gain[i, j], (k @ gain)[i, j]], den, scheduled[:, j])
            for j in range(2)) for i in range(2)])
    forced = states @ output.T
    forced[:, 1] += theta[0] * inputs[:, 0]
    impulse = np.r_[1., np.zeros(len(inputs) - 1)]
    homogeneous = np.stack([
        np.column_stack([lfilter([output[i, j], (output @ k)[i, j]], den, impulse) for i in range(2)])
        for j in range(2)], axis=-1)
    offset = np.broadcast_to(np.eye(2), homogeneous.shape)
    return forced, np.concatenate([homogeneous, offset], axis=2)


def fit(buffer, nominal, dt, config):
    values = np.asarray(buffer, dtype=float)
    steering, gravity, yaw, force, speed = values.T
    if not np.isfinite(values).all():
        return {'reason': 'nonfinite_measurement'}
    if speed.min() <= config['min_speed_mps'] or np.ptp(speed) > config['max_speed_span_mps']:
        return {'reason': 'speed_range', 'speed_span_mps': float(np.ptp(speed)),
                'mean_speed_mps': float(speed.mean())}
    if steering.std() < config['min_steer_std_rad']:
        return {'reason': 'insufficient_steering_excitation'}
    mean_speed = float(speed.mean())
    inputs = np.column_stack([steering, gravity])
    observed = np.column_stack([yaw, force])
    weights = np.array([config['yaw_sigma_radps'], config['force_sigma_mps2']])
    nominal_ratio = np.array([nominal.cf_n_per_rad, nominal.cr_n_per_rad]) / nominal.mass_kg

    def profile(theta):
        forced, nuisance = response(theta, nominal, mean_speed, dt, inputs)
        linear = (nuisance / weights[None, :, None]).reshape(-1, 4)
        diff = ((observed - forced) / weights).ravel()
        coefficient, _, rank, _ = np.linalg.lstsq(linear, diff, rcond=None)
        if rank != 4:
            raise ValueError('singular nuisance profile')
        return diff - linear @ coefficient, coefficient

    low, high = config['ratio_bounds']
    try:
        result = least_squares(lambda p: profile(p)[0], nominal_ratio, bounds=(low, high),
            x_scale=nominal_ratio, max_nfev=32, ftol=1e-7, xtol=1e-7, gtol=1e-7)
        if not result.success:
            return {'reason': 'optimizer_failed'}
        residual, nuisance = profile(result.x)
        error = residual.reshape(-1, 2) * weights
        rmse = np.sqrt(np.mean(error**2, axis=0))
        singular = np.linalg.svd(result.jac * nominal_ratio, compute_uv=False)
        status = dict(theta=result.x.tolist(), yaw_rmse_radps=float(rmse[0]), force_rmse_mps2=float(rmse[1]),
            kinematic_ay_rmse_mps2=float(rmse[1]), mean_speed_mps=mean_speed,
            speed_span_mps=float(np.ptp(speed)), singular=singular.tolist(), nuisance=nuisance.tolist())
        if min(result.x - low) <= config['interior_margin'] or min(high - result.x) <= config['interior_margin']:
            return dict(status, reason='bounds_active')
        if singular[-1] < config['min_scaled_singular'] or singular[0] / singular[-1] > config['max_scaled_condition']:
            return dict(status, reason='two_ratio_information_insufficient')
        if rmse[0] > config['max_yaw_rmse_radps'] or rmse[1] > config['max_force_rmse_mps2']:
            return dict(status, reason='model_residual_high')
        multiplier = max(1, round(config['cluster_s'] / dt)) * max(1., residual @ residual / (len(residual) - 6))
        covariance = multiplier * np.linalg.inv(result.jac.T @ result.jac)
        scales = np.sqrt(np.diag(covariance))
        if not np.isfinite(scales).all() or min(scales) <= 0.:
            return dict(status, reason='invalid_local_scale')
        return dict(status, reason='fit', scales=scales.tolist(), covariance=covariance.tolist())
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return {'reason': 'numeric_failure'}


def understeer(theta, nominal):
    cf, cr = np.asarray(theta).T
    return (nominal.lr_m / cf - nominal.lf_m / cr) / (nominal.lf_m + nominal.lr_m)


def box(theta, scales, multiplier, tolerance, nominal):
    center = np.asarray(theta)
    half = multiplier * np.asarray(scales)
    low, high = center - half, center + half
    inside = np.all(low >= center / (1 + tolerance)) and np.all(high <= center / (1 - tolerance))
    # K_us decreases in Cf/m and increases in Cr/m for positive ratios.
    ku_center = float(understeer(center, nominal))
    ku_bounds = ([float(understeer([high[0], low[1]], nominal)), float(understeer([low[0], high[1]], nominal))]
                 if min(low) > 0 else None)
    return dict(lower=low.tolist(), upper=high.tolist(), narrow=bool(inside), ku=ku_center, ku_bounds=ku_bounds,
        relative_half_width_pct=(100 * half / center).tolist())
