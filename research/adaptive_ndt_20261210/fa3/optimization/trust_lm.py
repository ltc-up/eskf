"""Research-only six-dimensional damped trust-region solver.

The callback returns (cost, analytic_gradient, optional_GN_matrix, diagnostics)
in scaled metre coordinates. No finite-difference derivative is used by solver.
"""
from dataclasses import dataclass
import hashlib
import numpy as np


@dataclass(frozen=True)
class LMSettings:
    max_iterations: int = 60
    max_rejections: int = 12
    initial_radius_m: float = .25
    max_radius_m: float = 2.
    initial_damping: float = 1e-3
    accept_ratio: float = .1
    gradient_tol: float = 1e-5
    step_tol_m: float = 1e-6
    relative_cost_tol: float = 1e-9


def _read(fun, z):
    f, g, H, info = fun(z)
    f = float(f)
    g = np.asarray(g, float)
    if not np.isfinite(f) or g.shape != (6,) or not np.isfinite(g).all():
        raise ValueError('nonfinite cost/gradient or gradient shape != 6')
    if H is not None:
        H = np.asarray(H, float)
        if H.shape != (6, 6) or not np.isfinite(H).all():
            raise ValueError('invalid GN matrix')
        H = .5 * (H + H.T)
        if np.linalg.eigvalsh(H).min() < -1e-8 * max(1., np.linalg.norm(H, 2)):
            raise ValueError('GN matrix is not positive semidefinite')
    return f, g, H, dict(info)


def _projected_gradient(z, g, bounds):
    v = g.copy()
    v[(z <= bounds[:, 0] + 1e-12) & (g > 0)] = 0.
    v[(z >= bounds[:, 1] - 1e-12) & (g < 0)] = 0.
    return v


def minimize(fun, bounds, z0=None, settings=LMSettings()):
    """Minimize a smooth piece while checking the actual callback at every trial.

    `fun` may refresh associations on each evaluation (H1) or keep them frozen
    (H2 inner). The diagnostics can include an `association_signature` value.
    """
    bounds = np.asarray(bounds, float)
    if bounds.shape != (6, 2) or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError('bounds must have shape (6,2) with low < high')
    z = np.zeros(6) if z0 is None else np.asarray(z0, float).copy()
    if z.shape != (6,) or not np.isfinite(z).all() or np.any(z < bounds[:, 0] - 1e-10) or np.any(z > bounds[:, 1] + 1e-10):
        raise ValueError('initial pose outside bounds')
    z = np.clip(z, bounds[:, 0], bounds[:, 1])
    f, g, H, info = _read(fun, z)
    B = np.eye(6) if H is None else H.copy()
    radius = settings.initial_radius_m
    damping = settings.initial_damping
    history = []
    accepted = rejected = 0
    status = 'iteration_limit'
    for iteration in range(settings.max_iterations):
        pg = _projected_gradient(z, g, bounds)
        if np.linalg.norm(pg, np.inf) <= settings.gradient_tol:
            status = 'gradient_tolerance'; break
        for attempt in range(settings.max_rejections):
            Bmodel = B if H is None else H
            active = ((z <= bounds[:, 0] + 1e-12) & (g > 0)) | ((z >= bounds[:, 1] - 1e-12) & (g < 0))
            free = ~active
            d = np.zeros(6)
            try:
                d[free] = np.linalg.solve(Bmodel[np.ix_(free, free)] + damping * np.eye(int(free.sum())), -g[free])
            except np.linalg.LinAlgError:
                d[free] = -g[free] / max(damping, 1.)
            norm = np.linalg.norm(d)
            if norm > radius:
                d *= radius / norm
            # Keep the direction and scale the full step until every physical
            # bound is satisfied. This is an active-box trust proposal.
            alpha = 1.
            for k in range(6):
                if d[k] > 0:
                    alpha = min(alpha, (bounds[k, 1] - z[k]) / d[k])
                elif d[k] < 0:
                    alpha = min(alpha, (bounds[k, 0] - z[k]) / d[k])
            d *= max(0., min(1., alpha))
            step_norm = float(np.linalg.norm(d))
            if step_norm <= settings.step_tol_m:
                status = 'gradient_tolerance' if np.linalg.norm(pg, np.inf) <= settings.gradient_tol else 'bound_or_step_stall'
                break
            predicted = float(-g @ d - .5 * d @ Bmodel @ d)
            if predicted <= 0 or not np.isfinite(predicted):
                trial = None; actual = float('-inf'); ratio = float('-inf')
            else:
                trial = _read(fun, z + d)
                actual = f - trial[0]
                ratio = actual / predicted
            ok = bool(trial is not None and actual > 0 and ratio >= settings.accept_ratio)
            eigen = np.linalg.eigvalsh(Bmodel)
            history.append({'iteration': iteration, 'attempt': attempt,
                            'cost': f, 'trial_cost': None if trial is None else trial[0],
                            'predicted_decrease': predicted, 'actual_decrease': actual,
                            'ratio': ratio, 'damping': damping, 'radius_m': radius,
                            'gradient_scaled': g.tolist(),
                            'projected_gradient_scaled': pg.tolist(),
                            'curvature_model': 'gauss_newton' if H is not None else 'bfgs',
                            'curvature_sha256': hashlib.sha256(np.ascontiguousarray(Bmodel).tobytes()).hexdigest(),
                            'curvature_diagonal': np.diag(Bmodel).tolist(),
                            'curvature_eigen_min_max': [float(eigen[0]), float(eigen[-1])],
                            'step_scaled_m': d.tolist(), 'step_norm_m': step_norm,
                            'accepted': ok,
                            'association_before': info.get('association_signature'),
                            'association_after': None if trial is None else trial[3].get('association_signature')})
            if ok:
                old_z, old_g, old_f = z, g, f
                z = z + d
                f, g, H, info = trial
                accepted += 1
                if H is None:
                    y = g - old_g
                    sy = float(d @ y)
                    Bd = B @ d
                    sBs = float(d @ Bd)
                    if sy > 1e-12 and sBs > 1e-12:
                        B = B + np.outer(y, y) / sy - np.outer(Bd, Bd) / sBs
                        B = .5 * (B + B.T)
                else:
                    B = H.copy()
                if ratio > .75:
                    damping = max(1e-12, damping / 2)
                    if step_norm >= .9 * radius:
                        radius = min(settings.max_radius_m, radius * 2)
                elif ratio < .25:
                    radius *= .5
                if old_f - f <= settings.relative_cost_tol * max(1., abs(old_f)):
                    status = 'relative_cost_tolerance'
                break
            rejected += 1
            damping = min(1e15, damping * 4)
            radius = max(1e-10, radius * .5)
        else:
            status = 'rejection_limit'
        if status != 'iteration_limit':
            break
    return {'z_scaled_m': z.tolist(), 'cost': f, 'gradient_scaled': g.tolist(),
            'projected_gradient_inf': float(np.linalg.norm(_projected_gradient(z, g, bounds), np.inf)),
            'status': status, 'converged': status == 'gradient_tolerance',
            'iterations': iteration + 1 if settings.max_iterations else 0,
            'accepted_steps': accepted, 'rejected_steps': rejected,
            'damping_final': damping, 'radius_final_m': radius,
            'diagnostics': info, 'history': history}
