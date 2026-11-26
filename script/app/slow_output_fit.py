"""Refine a slow candidate on its two qualified measurement windows."""

from dataclasses import replace

import numpy as np
from scipy.optimize import least_squares


def refine_candidate(candidate, rows, nominal, fit, rules, period, response):
    """Fit yaw and specific force, profiling an initial state per window."""
    scales = np.array([fit["yaw_sigma_radps"], fit["force_sigma_mps2"]])
    windows = []
    for window in (candidate.first, candidate.second):
        samples = np.array([row["sample"] for row in rows[window.first:window.end + 1]])
        speed, steer, gravity, yaw, force = samples.T
        if np.ptp(speed) > fit["max_speed_span_mps"]:
            return None
        windows.append((float(speed.mean()), np.column_stack((steer, gravity)),
                        np.column_stack((yaw, force))))

    def residual(theta):
        vehicle = replace(nominal, inertia_kgm2=theta[2] * nominal.mass_kg)
        errors = []
        for speed, inputs, measured in windows:
            forced, nuisance = response(theta[:2], vehicle, speed, period, inputs)
            basis = (nuisance[:, :, :2] / scales[None, :, None]).reshape(-1, 2)
            difference = ((measured - forced) / scales).ravel()
            state, _, rank, _ = np.linalg.lstsq(basis, difference, rcond=None)
            if rank != 2:
                raise ValueError("initial state is unobservable")
            errors.append(difference - basis @ state)
        return np.concatenate(errors)

    cf_lower, cf_upper = rules["stiffness_bounds"]
    rho_lower, rho_upper = rules["inertia_bounds"]
    try:
        result = least_squares(residual, candidate.theta,
                               bounds=([cf_lower, cf_lower, rho_lower], [cf_upper, cf_upper, rho_upper]),
                               x_scale=candidate.theta, max_nfev=32)
        if not result.success or np.any(result.active_mask):
            return None
        singular = np.linalg.svd(result.jac * candidate.theta, compute_uv=False)
        if singular[-1] <= np.finfo(float).eps * max(result.jac.shape) * singular[0]:
            return None
    except (ValueError, FloatingPointError, np.linalg.LinAlgError):
        return None

    # Keep the original covariance and include the displacement of its center.
    shift = result.x - candidate.theta
    covariance = candidate.covariance + np.outer(shift, shift)
    return replace(candidate, theta=result.x, covariance=covariance)
