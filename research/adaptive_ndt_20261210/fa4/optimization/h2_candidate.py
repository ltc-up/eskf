"""FA3 H1 and H2 research adapters; actual native cell export is required."""
import hashlib
import numpy as np
from scipy.spatial.transform import Rotation

from research.adaptive_ndt_20261210.fa1.optimization.patch_registration import left_jacobian, skew
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import NativeSurfaceScore, OFF7
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import minimize, LMSettings


def scale_and_bounds(source):
    source = np.asarray(source, float)
    if source.ndim != 2 or source.shape[1] != 3 or not len(source) or not np.isfinite(source).all():
        raise ValueError('source must contain finite 3D points')
    L = max(1e-6, float(np.sqrt(np.mean(np.sum((source - source.mean(0)) ** 2, axis=1)))))
    bounds = np.asarray([[-1.5, 1.5]] * 3 + [[-.08 * L, .08 * L]] * 3)
    return L, bounds


def _pose(source, seed_t, seed_R, z, L):
    w = z[3:] / L
    R = Rotation.from_rotvec(w).as_matrix() @ seed_R
    rot = source @ R.T
    x = rot + seed_t + z[:3]
    Jr = left_jacobian(w)
    P = np.zeros((len(source), 3, 6))
    P[:, :, :3] = np.eye(3)
    P[:, :, 3:] = -np.einsum('nij,jk->nik', np.asarray([skew(v) for v in rot]), Jr) / L
    return x, P


def _signature(ids):
    return hashlib.sha256(np.asarray(ids, dtype=np.int32).tobytes()).hexdigest()[:16]


class H1Objective:
    """FA2's exact S1/N and analytic gradient in scaled coordinates."""
    def __init__(self, native_export, components, source, seed_t, seed_R, geometric=True, resolution=1.5):
        self.source = np.asarray(source, float)
        self.seed_t = np.asarray(seed_t, float)
        self.seed_R = np.asarray(seed_R, float)
        self.L, self.bounds = scale_and_bounds(source)
        self.geometric = geometric
        self.field = NativeSurfaceScore(native_export, components, source, resolution)

    def __call__(self, z):
        delta = np.r_[z[:3], z[3:] / self.L]
        score, grad, diag = self.field.score_gradient(self.source, self.seed_t,
                                                       self.seed_R, delta, self.geometric)
        x, _ = _pose(self.source, self.seed_t, self.seed_R, z, self.L)
        diag = dict(diag)
        diag['association_signature'] = _signature(self.field._associations(x))
        return -score / len(self.source), -grad * np.r_[np.ones(3), np.ones(3) / self.L] / len(self.source), None, diag

    def solve(self, settings=LMSettings()):
        return minimize(self, self.bounds, settings=settings)


def _huber(norm, delta=2.):
    if norm <= delta:
        return .5 * norm * norm, 1.
    return delta * norm - .5 * delta * delta, delta / norm


class H2Objective:
    """DIRECT7 Gaussian responsibilities and frozen-weight robust plane GN."""
    def __init__(self, native_export, components, source, seed_t, seed_R,
                 resolution=1.5, sigma_g=.05, eta=.1, outlier_cost=2.,
                 hard_support_guard=True, robust='huber', gm_scale=2.):
        self.source = np.asarray(source, float)
        self.seed_t = np.asarray(seed_t, float)
        self.seed_R = np.asarray(seed_R, float)
        self.L, self.bounds = scale_and_bounds(source)
        self.resolution = float(resolution)
        self.sigma_g = float(sigma_g)
        self.d2 = float(native_export['gauss_d2'])
        self.eta = float(eta)
        self.outlier_cost = float(outlier_cost)
        self.hard_support_guard = bool(hard_support_guard)
        self.robust = str(robust)
        self.gm_scale = float(gm_scale)
        if self.robust not in ('huber', 'geman_mcclure') or self.gm_scale <= 0:
            raise ValueError('robust must be huber/geman_mcclure and gm_scale positive')
        if self.resolution <= 0 or self.sigma_g <= 0 or self.d2 <= 0 or self.eta <= 0 or self.outlier_cost <= 0:
            raise ValueError('resolution, sigma_g, native d2, eta and outlier cost must be positive')
        cells = native_export['gaussian_cells']
        self.keys = np.asarray([c['key'] for c in cells], dtype=np.int32).reshape(-1, 3)
        self.means = np.asarray([c['mean'] for c in cells], float).reshape(-1, 3)
        self.icov = np.asarray([c['inverse_covariance_row_major'] for c in cells], float).reshape(-1, 3, 3)
        if not np.isfinite(self.means).all() or not np.isfinite(self.icov).all():
            raise ValueError('nonfinite native Gaussian')
        self.sqrt_info = np.asarray([np.sqrt(self.d2) * np.linalg.cholesky(C).T for C in self.icov]).reshape(-1, 3, 3)
        self.key_to_cell = {tuple(k): i for i, k in enumerate(self.keys)}
        if len(self.key_to_cell) != len(self.keys):
            raise ValueError('duplicate native Gaussian key')
        self.components = {}
        for c in components:
            key = tuple(c['key'])
            if key in self.key_to_cell:
                self.components.setdefault(self.key_to_cell[key], []).append(c)
        for cell, cs in self.components.items():
            total = sum(int(c['point_count']) for c in cs)
            if total <= 0:
                raise ValueError('component point counts must be positive')
            self.components[cell] = [(c, int(c['point_count']) / total) for c in cs]
        seed_x, _ = _pose(self.source, self.seed_t, self.seed_R, np.zeros(6), self.L)
        self.seed_eligible = np.any(self.associations(seed_x) >= 0, axis=1)

    def associations(self, x):
        base = np.floor(x / self.resolution).astype(np.int32)
        ids = np.full((len(x), 7), -1, dtype=np.int32)
        for k, off in enumerate(OFF7):
            ids[:, k] = [self.key_to_cell.get(tuple(b + off), -1) for b in base]
        return ids

    def freeze(self, z):
        x, _ = _pose(self.source, self.seed_t, self.seed_R, z, self.L)
        ids = self.associations(x)
        terms = []
        plane_count = 0
        outlier_sum = 0.
        for i, row in enumerate(ids):
            valid = row[row >= 0]
            if not len(valid):
                outlier_sum += self.outlier_cost
                continue
            q = np.asarray([(x[i] - self.means[j]) @ self.icov[j] @ (x[i] - self.means[j]) for j in valid])
            # Scale with the outlier atom as well, avoiding underflow while
            # retaining a fixed, pose-independent eta in the denominator.
            logits = -.5 * self.d2 * q
            shift = max(float(logits.max()), float(np.log(self.eta)))
            weights = np.exp(logits - shift)
            outlier_weight = np.exp(np.log(self.eta) - shift)
            denominator = float(weights.sum() + outlier_weight)
            weights /= denominator
            outlier_sum += self.outlier_cost * outlier_weight / denominator
            for j, alpha in zip(valid, weights):
                fallback = 1.
                for c, pi in self.components.get(int(j), []):
                    n = np.asarray(c['normal'], float)
                    n /= np.linalg.norm(n)
                    dx = x[i] - np.asarray(c['mean'], float)
                    v = dx - (dx @ n) * n
                    R = float(c['radius'])
                    u = float(v @ v) / (R * R)
                    h = (1. - u) ** 2 if u < 1. else 0.
                    weight = float(alpha * pi * h)
                    if weight > 0:
                        terms.append((i, int(j), weight, n / self.sigma_g,
                                      np.asarray(c['mean'], float), 'plane'))
                        plane_count += 1
                    fallback -= pi * h
                if fallback > 1e-15:
                    terms.append((i, int(j), float(alpha * fallback),
                                  self.sqrt_info[j], self.means[j], 'native'))
        return FrozenH2(self, terms, outlier_sum, {'association_signature': _signature(ids),
                                      'native_pairs': int(np.count_nonzero(ids >= 0)),
                                      'plane_terms': plane_count,
                                      'covered_source_points': int(np.count_nonzero(np.any(ids >= 0, axis=1))),
                                      'seed_eligible_lost': int(np.count_nonzero(self.seed_eligible & ~np.any(ids >= 0, axis=1)))})

    def full_cost(self, z):
        frozen = self.freeze(z)
        value = frozen(z)[0]
        if self.hard_support_guard and frozen.info['seed_eligible_lost']:
            value = float('inf')
        return value, frozen.info

    def solve(self, settings=LMSettings(), max_outer=8, max_backtracks=1):
        z = np.zeros(6)
        full, info = self.full_cost(z)
        history = []
        status = 'outer_iteration_limit'
        for k in range(max_outer):
            frozen = self.freeze(z)
            inner = minimize(frozen, self.bounds, z0=z, settings=settings)
            proposal = np.asarray(inner['z_scaled_m'])
            trial = float('inf'); trial_info = {}; accepted = False; alpha = 1.
            attempts = []
            for bt in range(max_backtracks):
                alpha = 0.5 ** bt
                candidate = z + alpha * (proposal - z)
                trial, trial_info = self.full_cost(candidate)
                decrease = full - trial
                accepted = bool(np.isfinite(trial) and decrease > 1e-12)
                attempts.append({'backtrack':bt,'alpha':alpha,'trial_cost':trial,
                                 'actual_decrease':decrease,'accepted':accepted,
                                 'association_after':trial_info})
                if accepted:
                    proposal = candidate
                    break
            decrease = full - trial
            history.append({'outer_iteration': k, 'cost': full, 'trial_cost': trial,
                            'actual_decrease': decrease, 'accepted': accepted,
                            'accepted_alpha': alpha if accepted else None,
                            'association_before': info, 'association_after': trial_info,
                            'attempts':attempts,'inner': inner})
            if not accepted:
                status = 'outer_no_full_decrease' if np.linalg.norm(proposal - z) > settings.step_tol_m else inner['status']
                break
            step = float(np.linalg.norm(proposal - z))
            previous = full
            previous_info = info
            z, full, info = proposal, trial, trial_info
            if step <= settings.step_tol_m:
                status = 'outer_step_tolerance' if inner['converged'] and previous_info['association_signature'] == trial_info['association_signature'] else 'outer_step_stall'
                break
            if decrease <= settings.relative_cost_tol * max(1., abs(previous)):
                status = 'outer_relative_cost_tolerance'; break
        full_gradient = None
        full_pg = None
        if status in ('outer_step_tolerance', 'gradient_tolerance'):
            eps = 1e-6
            full_gradient = np.empty(6)
            for axis in range(6):
                d = np.zeros(6); d[axis] = eps
                zp = np.clip(z + d, self.bounds[:, 0], self.bounds[:, 1])
                zm = np.clip(z - d, self.bounds[:, 0], self.bounds[:, 1])
                fp, _ = self.full_cost(zp)
                fm, _ = self.full_cost(zm)
                full_gradient[axis] = (fp - fm) / (zp[axis] - zm[axis])
            if np.isfinite(full_gradient).all():
                projected = full_gradient.copy()
                projected[(z <= self.bounds[:, 0] + 1e-12) & (projected > 0)] = 0.
                projected[(z >= self.bounds[:, 1] - 1e-12) & (projected < 0)] = 0.
                full_pg = float(np.linalg.norm(projected, np.inf))
                if full_pg > settings.gradient_tol:
                    status = 'outer_full_gradient_not_stationary'
            else:
                status = 'outer_nonsmooth_or_coverage_boundary'
        return {'z_scaled_m': z.tolist(), 'cost': full, 'status': status,
                'converged': status in ('outer_step_tolerance', 'gradient_tolerance'),
                'full_gradient_fd_scaled': None if full_gradient is None else full_gradient.tolist(),
                'full_projected_gradient_inf': full_pg,
                'outer_iterations': len(history), 'diagnostics': info, 'history': history}


class FrozenH2:
    def __init__(self, parent, terms, outlier_sum, info):
        self.parent, self.terms, self.outlier_sum, self.info = parent, terms, outlier_sum, info

    def __call__(self, z):
        p = self.parent
        x, P = _pose(p.source, p.seed_t, p.seed_R, z, p.L)
        cost = self.outlier_sum
        g = np.zeros(6)
        H = np.zeros((6, 6))
        for i, _, weight, A, centre, kind in self.terms:
            A = np.atleast_2d(A)
            residual = A @ (x[i] - centre)
            J = A @ P[i]
            norm = float(np.linalg.norm(residual))
            if p.robust == 'geman_mcclure':
                c=p.gm_scale; den=c*c+norm*norm
                loss=.5*c*c*norm*norm/den
                robust=(c**4)/(den*den)
            else:
                loss, robust = _huber(norm)
            cost += weight * loss
            g += weight * robust * (J.T @ residual)
            H += weight * robust * (J.T @ J)
        N = len(p.source)
        return cost / N, g / N, H / N, self.info
