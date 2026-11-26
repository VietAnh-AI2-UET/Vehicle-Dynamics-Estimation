"""Compare profiled stiffness estimates on the original later yaw and force measurements."""

from dataclasses import replace
from math import hypot, sqrt

import numpy as np

from hold_first import HoldFirst
from paired_witness import compare_at
from raw_model import bounded, compatible


def inertia_information(phi, sigma):
    """Remove the two nuisance stiffness columns before measuring inertia information."""
    stiffness, inertia = phi[:, :2], phi[:, 2]
    coeff, _, rank, _ = np.linalg.lstsq(stiffness, inertia, rcond=None)
    remaining = float(np.linalg.norm(inertia - stiffness @ coeff))
    original = float(np.linalg.norm(inertia))
    resolved = rank == 2 and remaining > np.finfo(float).eps * original
    return dict(residual_column_fraction=remaining / original if original else None,
                conditional_rho_noise_m2=sigma / remaining if resolved else None)


def profile(candidate, held_rho, held_variance, weight):
    """Constrain the joint quadratic to one inertia and propagate its marginal variance."""
    if weight == 1.:
        return candidate
    p = candidate.covariance
    rho = candidate.theta[2]
    target = weight * rho + (1. - weight) * held_rho
    slope = p[:, 2] / p[2, 2]
    theta = candidate.theta + (target - rho) * slope
    sigma = weight * sqrt(p[2, 2]) + (1. - weight) * sqrt(held_variance)
    adjusted = p + (sigma ** 2 - p[2, 2]) * np.outer(slope, slope)
    np.linalg.cholesky(adjusted)
    return replace(candidate, theta=theta, covariance=adjusted)


def cost(mode, metrics, scale):
    yaw = metrics['yaw_rmse'] / scale['yaw_rmse']
    force = metrics['force_rmse'] / scale['force_rmse']
    return yaw if mode == 'yaw' else hypot(yaw, force)


class InertiaWitnessLearner(HoldFirst):
    def __init__(self, *args, review_mode, weights, comparison_log, refine=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.review_mode = review_mode
        self.weights = weights
        self.comparison_log = comparison_log
        self.refine = refine

    def commit(self, stamp, candidate, probe):
        assert self.rows[stamp]['gate'] and probe['gate'] and not probe['failed_metrics']
        held_model = replace(candidate, theta=self.theta)
        evidence = []
        eligible = [(cost(self.review_mode, probe['candidate'], self.limits), -1., candidate, probe)]
        for weight in self.weights:
            if weight == 1.:
                continue
            constrained = profile(candidate, self.theta[2], self.covariance[2, 2], weight)
            estimate = constrained.theta
            item = dict(weight=weight, theta=estimate.tolist(), covariance=constrained.covariance.tolist())
            if (not bounded(estimate, self.rules)
                    or not all(compatible(estimate, fit.independent, self.rules)
                               for fit in (candidate.first, candidate.second))):
                evidence.append(dict(item, status='incompatible_with_independent_fits'))
                continue
            compared = compare_at(self.forecast, constrained, held_model, self.rows, stamp, self.limits)
            assert compared is not None and compared['gate']
            for key in ('oldest_tick', 'start_tick', 'stop_tick', 'source_sequence_sha256'):
                assert compared[key] == probe[key]
            assert compared['held'] == probe['held']
            force_gain = compared['held']['force_rmse'] - compared['candidate']['force_rmse']
            item.update(force_gain_mps2=force_gain, metrics=compared['candidate'])
            if force_gain < self.threshold:
                evidence.append(dict(item, status='force_gain'))
                continue
            metric = cost(self.review_mode, compared['candidate'], self.limits)
            evidence.append(dict(item, status='eligible', comparison_cost=metric))
            proof = dict(compared, failed_metrics=[], force_gain_mps2=force_gain,
                         threshold_mps2=self.threshold, held_version=self.version,
                         held_theta=probe['held_theta'], frame_sha256=probe['frame_sha256'])
            eligible.append((metric, -weight, constrained, proof))
        _, weight, selected, selected_probe = min(eligible, key=lambda entry: entry[:2])
        refinement = None
        if self.refine is not None:
            refined = self.refine(candidate)
            if refined is not None and all(compatible(refined.theta, fit.independent, self.rules)
                                           for fit in (candidate.first, candidate.second)):
                checked = compare_at(self.forecast, refined, held_model, self.rows, stamp, self.limits)
                assert checked is not None and checked['gate']
                force_gain = checked['held']['force_rmse'] - checked['candidate']['force_rmse']
                if checked['absolute_pass'] and force_gain >= self.threshold:
                    refinement = dict(before=selected.theta.tolist(), after=refined.theta.tolist(),
                                      witness=checked['candidate'])
                    selected = refined
                    selected_probe = dict(checked, failed_metrics=[], force_gain_mps2=force_gain,
                                          threshold_mps2=self.threshold, held_version=self.version,
                                          held_theta=probe['held_theta'], frame_sha256=probe['frame_sha256'])
        p = candidate.covariance
        correlations = p[:2, 2] / np.sqrt(np.diag(p)[:2] * p[2, 2])
        self.comparison_log(dict(
            issued_tick=stamp, held_version=self.version, held_theta=self.theta.tolist(),
            staged_theta=candidate.theta.tolist(), joint_witness=probe['candidate'],
            joint_force_gain_mps2=probe['force_gain_mps2'], joint_covariance=p.tolist(),
            rho_correlations=correlations.tolist(), alternatives=evidence, selected_weight=-weight,
            frame_sha256=probe['frame_sha256'], witness_sha256=probe['source_sequence_sha256'],
            windows=[dict(oldest=fit.oldest, end=fit.end, theta=fit.independent.tolist(),
                          **inertia_information(fit.phi, self.rules['axle_force_speed_noise']))
                     for fit in (candidate.first, candidate.second)]))
        result = super().commit(stamp, selected, selected_probe)
        if refinement is not None:
            self.publication['output_error_refinement'] = refinement
        return result
