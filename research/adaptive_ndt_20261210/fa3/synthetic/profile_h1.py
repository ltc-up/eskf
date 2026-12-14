"""Analytic normal extremum and numerical profiles of FA2's s*G gate."""
import numpy as np
from scipy.optimize import minimize, minimize_scalar


def profile(native_mean, inverse_covariance, centre, normal, tangent_point,
            sigma=.05, radius=1.5, d2=1., amplit=1., r_values=None):
    """Return profile at a fixed tangent coordinate, including native control.

    `tangent_point` lies in the plane through `centre`. The analytic normal
    stationary point is valid only while this tangent point is fixed.
    """
    mu = np.asarray(native_mean, float)
    C = np.asarray(inverse_covariance, float)
    c = np.asarray(centre, float)
    n = np.asarray(normal, float)
    n /= np.linalg.norm(n)
    v = np.asarray(tangent_point, float) - c
    v -= (v @ n) * n
    u = float(v @ v) / radius**2
    h = (1. - u)**2 if u < 1. else 0.
    a = float(n @ C @ n)
    b = float(n @ C @ (c + v - mu))
    r_star = -d2 * b / (d2 * a + h / sigma**2)
    native_star = -b / a
    if r_values is None:
        r_values = np.linspace(-.2, .2, 801)
    r_values = np.asarray(r_values, float)
    x = c + v + r_values[:, None] * n
    dx = x - mu
    q = np.einsum('ni,ij,nj->n', dx, C, dx)
    native = amplit * np.exp(-.5 * d2 * q)
    modulated = native * np.exp(-.5 * r_values**2 * h / sigma**2)
    return {'r_m': r_values, 'native': native, 'modulated': modulated,
            'normal_stationary_m': r_star, 'native_stationary_m': native_star,
            'taper': h, 'a': a, 'b': b}


def product_gradient(x, native_mean, inverse_covariance, centre, normal,
                     sigma=.05, radius=1.5, d2=1., amplitude=1.):
    """Full 3D s*G and gradient, including the tangent taper derivative."""
    x = np.asarray(x, float)
    mu = np.asarray(native_mean, float)
    C = np.asarray(inverse_covariance, float)
    c = np.asarray(centre, float)
    n = np.asarray(normal, float)
    n /= np.linalg.norm(n)
    dx = x - c
    r = float(n @ dx)
    v = dx - r*n
    u = float(v @ v) / radius**2
    if u < 1.:
        h = (1.-u)**2
        gh = -4*(1.-u)*v/radius**2
    else:
        h = 0.
        gh = np.zeros(3)
    dm = x - mu
    log_score = -.5*d2*(dm @ C @ dm) - .5*(r/sigma)**2*h
    score = amplitude*np.exp(log_score)
    gradient = -score*(d2*(C @ dm) + r*h*n/sigma**2 + .5*(r/sigma)**2*gh)
    return float(score), gradient


def full_extremum(native_mean, inverse_covariance, centre, normal,
                  sigma=.05, radius=1.5, d2=1., starts=None):
    """Deterministic multistart stationary candidates of the full 3D product.

    Native score is <= amplitude and the gate is <= 1, so a native centre
    outside finite support has a certified global maximum at that centre.
    For other cases these are local numerical extrema, not a global proof.
    """
    mu = np.asarray(native_mean, float)
    c = np.asarray(centre, float)
    n = np.asarray(normal, float); n /= np.linalg.norm(n)
    if starts is None:
        starts = [c, mu, c + .5*(mu-c), c + np.array([radius, 0., 0.])]
    found = []
    for initial in starts:
        result = minimize(lambda x: (-product_gradient(x, mu, inverse_covariance,
                                                       c, n, sigma, radius, d2)[0],
                                     -product_gradient(x, mu, inverse_covariance,
                                                       c, n, sigma, radius, d2)[1]),
                          np.asarray(initial, float), jac=True, method='BFGS',
                          options={'gtol': 1e-10, 'maxiter': 200})
        score, gradient = product_gradient(result.x, mu, inverse_covariance,
                                           c, n, sigma, radius, d2)
        found.append({'xyz_m': result.x.tolist(), 'score': score,
                      'normal_residual_m': float(n @ (result.x-c)),
                      'gradient_norm': float(np.linalg.norm(gradient)),
                      'optimizer_success': bool(result.success)})
    return sorted(found, key=lambda item: item['score'], reverse=True)


def complete_direct7_extrema(field, x_slabs, y=.2, z_limits=(.15, .35),
                             plane_z=.2, boundary_eps=1e-7):
    """Profile the *summed* H1 score over fixed-DIRECT7 slabs.

    `field` is a NativeSurfaceScore with actual synthetic cells/components.
    Within each open slab the association set is fixed. At the shared boundary
    it may jump, so one-sided limits are reported separately. The numerical
    maximization is a deterministic diagnostic, not a global proof.
    """
    source = np.zeros((1, 3))
    seed = np.zeros(3)
    R = np.eye(3)

    def evaluate(x, z):
        delta = np.array([x, y, z, 0., 0., 0.])
        score, gradient, diag = field.score_gradient(source, seed, R, delta, True)
        return score, np.array([gradient[0], gradient[2]]), diag

    slab_results = []
    for left, right in x_slabs:
        lo, hi = left + boundary_eps, right - boundary_eps
        bounds = [(lo, hi), tuple(z_limits)]
        candidates = []
        for x0 in (lo, (lo+hi)/2, hi):
            result = minimize(lambda v: (-evaluate(v[0], v[1])[0],
                                         -evaluate(v[0], v[1])[1]),
                              np.array([x0, plane_z]), jac=True,
                              bounds=bounds, method='L-BFGS-B')
            score, gradient, diag = evaluate(*result.x)
            candidates.append({'xz_m': result.x.tolist(), 'score': score,
                               'gradient_xz': gradient.tolist(),
                               'native_pairs': diag['native_pairs'],
                               'optimizer_success': bool(result.success)})
        plane = minimize_scalar(lambda x: -evaluate(x, plane_z)[0],
                                bounds=(lo, hi), method='bounded')
        plane_score, _, _ = evaluate(float(plane.x), plane_z)
        slab_results.append({'bounds_x_m': [left, right],
                             'best': max(candidates, key=lambda q: q['score']),
                             'best_plane_x_m': float(plane.x),
                             'best_plane_score': plane_score})
    boundaries = []
    for boundary in [slab[1] for slab in x_slabs[:-1]]:
        left_score, _, left_diag = evaluate(boundary-boundary_eps, plane_z)
        right_score, _, right_diag = evaluate(boundary+boundary_eps, plane_z)
        boundaries.append({'x_m': boundary, 'z_m': plane_z,
                           'left_score': left_score, 'right_score': right_score,
                           'jump_right_minus_left': right_score-left_score,
                           'left_native_pairs': left_diag['native_pairs'],
                           'right_native_pairs': right_diag['native_pairs']})
    best = max((s['best'] for s in slab_results), key=lambda q: q['score'])
    return {'slabs': slab_results, 'boundaries': boundaries,
            'best_xz_m': best['xz_m'], 'best_score': best['score'],
            'best_plane_score': max(s['best_plane_score'] for s in slab_results),
            'best_normal_shift_m': best['xz_m'][1]-plane_z,
            'scope': 'fixed-y two-dimensional summed DIRECT7 H1 objective'}
