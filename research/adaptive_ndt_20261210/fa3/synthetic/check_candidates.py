"""Small deterministic analytic/synthetic checks; no bag or native build."""
import json
import argparse
import hashlib
from pathlib import Path
import numpy as np
import scipy

from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components, NativeSurfaceScore
from research.adaptive_ndt_20261210.fa3.optimization.candidates import H1Objective, H2Objective
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import minimize, LMSettings
from research.adaptive_ndt_20261210.fa3.synthetic.profile_h1 import profile, product_gradient, full_extremum, complete_direct7_extrema


def fixture():
    # Synthetic fixture only: real use requires actual native PCL-OMP export.
    C = np.diag([4., 4., 9.])
    native = {'gauss_d1': -1., 'gauss_d2': 1.,
              'gaussian_cells': [{'key': [0, 0, 0], 'mean': [.25, .25, .25],
                                  'inverse_covariance_row_major': C.ravel().tolist(),
                                  'point_count': 12}], 'point_support': []}
    component = {'key': [0, 0, 0], 'mean': np.array([.25, .25, .2]),
                 'normal': np.array([0., 0., 1.]), 'sigma': .05,
                 'radius': 1.5, 'point_count': 12}
    source = np.array([[.1, .1, .12], [.2, .25, .22], [.3, .3, .3], [.4, .2, .18]])
    return native, [component], source


def fd_gradient(fun, z, eps=1e-6):
    out = np.empty(6)
    for k in range(6):
        e = np.zeros(6); e[k] = eps
        out[k] = (fun(z + e)[0] - fun(z - e)[0]) / (2 * eps)
    return out


def fd_gradient_jacobian(fun, z, eps=2e-6):
    J = np.empty((6, 6))
    for k in range(6):
        e = np.zeros(6); e[k] = eps
        J[:, k] = (fun(z + e)[1] - fun(z - e)[1]) / (2 * eps)
    return J


def fd_cost_hessian(fun, z, eps=1e-5):
    H = np.empty((6, 6))
    f0 = fun(z)[0]
    for i in range(6):
        ei = np.zeros(6); ei[i] = eps
        H[i, i] = (fun(z + ei)[0] - 2*f0 + fun(z - ei)[0]) / eps**2
        for j in range(i):
            ej = np.zeros(6); ej[j] = eps
            H[i, j] = H[j, i] = (fun(z+ei+ej)[0]-fun(z+ei-ej)[0]
                                      -fun(z-ei+ej)[0]+fun(z-ei-ej)[0])/(4*eps**2)
    return H


def derivative_audit(fun, z):
    analytic = fun(z)[1]
    fd = fd_gradient(fun, z)
    Jg = fd_gradient_jacobian(fun, z)
    Hf = fd_cost_hessian(fun, z)
    return {'objective_gradient_fd_max_error': float(np.max(np.abs(analytic-fd))),
            'gradient_jacobian_vs_cost_hessian_max_error': float(np.max(np.abs(Jg-Hf))),
            'gradient_jacobian_vs_cost_hessian_relative_frobenius': float(np.linalg.norm(Jg-Hf)/max(1.,np.linalg.norm(Jg))),
            'gradient_jacobian_symmetry_max_error': float(np.max(np.abs(Jg-Jg.T))),
            'gradient_jacobian_frobenius': float(np.linalg.norm(Jg)),
            'cost_hessian_frobenius': float(np.linalg.norm(Hf))}


def native_cell(key, mean, inverse_covariance, count=30):
    return {'key': list(key), 'mean': np.asarray(mean, float).tolist(),
            'inverse_covariance_row_major': np.asarray(inverse_covariance, float).ravel().tolist(),
            'point_count': count}


def native_fixture(cells):
    return {'gauss_d1': -1., 'gauss_d2': 1.,
            'gaussian_cells': cells, 'point_support': []}


def h1_geometry_matrix(audit):
    # A long guardrail occupies six distinct native voxels. The normal is
    # transverse to the long direction; all map geometry comes from FA2's
    # inherited component builder, with its fixed preregistered settings.
    guard_map = np.array([[x, .2, z] for x in np.linspace(.1, 8.9, 60)
                          for z in np.linspace(.2, 1.2, 7)])
    guard_comps, guard_stats = build_components(guard_map)
    assert len(guard_comps) == 6
    guard_cells = [native_cell(q['key'], q['mean'], np.diag([.5, 16., 4.]))
                   for q in guard_comps]
    guard_source = np.array([[1.5*k+.75, .2, .7] for k in range(6)])
    guard = H1Objective(native_fixture(guard_cells), guard_comps, guard_source,
                        np.zeros(3), np.eye(3))
    guard_profile = []
    for normal_shift in (-.05, 0., .05):
        z = np.zeros(6); z[1] = normal_shift
        cost, _, _, diag = guard(z)
        guard_profile.append({'normal_shift_m': normal_shift, 'score_sum': -cost*len(guard_source),
                              'native_pairs': diag['native_pairs'],
                              'covered_source_points': diag['covered_source_points']})
    assert guard_profile[1]['score_sum'] > max(guard_profile[0]['score_sum'], guard_profile[2]['score_sum'])
    audit['H1_long_guardrail'] = {'length_m': 8.8, 'map_points': len(guard_map),
        'voxel_count': guard_stats['voxel_count'], 'accepted_components': len(guard_comps),
        'profile': guard_profile}

    # Slanted wall: inherited normal estimation plus full-product extremum.
    n = np.array([1., 0., 1.])/np.sqrt(2)
    u = np.array([1., 0., -1.])/np.sqrt(2)
    v = np.array([0., 1., 0.])
    centre = np.array([.75, .75, .75])
    slope_map = np.array([centre+a*u+b*v for a in np.linspace(-.4, .4, 11)
                          for b in np.linspace(-.4, .4, 11)])
    slope_comps, slope_stats = build_components(slope_map)
    assert len(slope_comps) == 1 and abs(float(np.asarray(slope_comps[0]['normal'])@n)) > .99
    slope_source = np.array([centre+.1*u, centre-.1*u, centre+.1*v, centre-.1*v])
    slope_native = native_fixture([native_cell([0,0,0], centre+.06*n, np.eye(3)*5)])
    slope_obj = H1Objective(slope_native, slope_comps, slope_source, np.zeros(3), np.eye(3))
    slope_fd = derivative_audit(slope_obj, np.array([.005, -.004, .003, .0002, -.0001, .0003]))
    slope_extrema = full_extremum(centre+.06*n, np.eye(3)*5,
                                 slope_comps[0]['mean'], slope_comps[0]['normal'])
    assert slope_fd['objective_gradient_fd_max_error'] < 1e-6
    assert slope_extrema[0]['gradient_norm'] < 1e-6
    audit['H1_slanted_wall'] = {'map_points': len(slope_map),
        'accepted_components': slope_stats['accepted_components'],
        'fitted_normal_abs_dot_truth': abs(float(np.asarray(slope_comps[0]['normal'])@n)),
        'six_d_derivative': slope_fd, 'full_product_best': slope_extrema[0]}

    # Orthogonal x/y walls share one native cell. At the true intersection
    # the positive native response and both gates attain their upper bounds.
    grid = np.linspace(.1, 1.3, 9)
    corner_map = np.array([[.75, y, z] for y in grid for z in grid]
                          + [[x, .75, z] for x in grid for z in grid])
    corner_comps, corner_stats = build_components(corner_map)
    assert len(corner_comps) == 2
    corner_native = native_fixture([native_cell([0,0,0], [.75,.75,.7], np.diag([6.,6.,3.]))])
    corner_field = NativeSurfaceScore(corner_native, corner_comps, np.zeros((1,3)))
    corner_scores = {}
    for label, point in [('intersection', [.75,.75,.7]),
                         ('off_x', [.8,.75,.7]), ('off_y', [.75,.8,.7]),
                         ('off_both', [.8,.8,.7])]:
        score, _, _ = corner_field.score_gradient(np.asarray([point]), np.zeros(3),
                                                 np.eye(3), np.zeros(6), True)
        corner_scores[label] = score
    assert abs(corner_scores['intersection']-1.) < 1e-12
    assert all(corner_scores['intersection'] > val for label,val in corner_scores.items() if label != 'intersection')
    audit['H1_orthogonal_walls'] = {'map_points': len(corner_map),
        'accepted_components': corner_stats['accepted_components'],
        'component_point_counts': [q['point_count'] for q in corner_comps],
        'scores': corner_scores, 'intersection_global_bound': 1.}

    # Full H1 sum over all DIRECT7 pairs. Association identity changes at
    # x=3 m, while the maximum inside each open slab is optimized in x/z.
    cross_cells = [native_cell([k,0,0], [x,.2,.28], np.diag([.8,4.,9.]))
                   for k,x in enumerate((1.4,2.25,3.75))]
    cross_components = [{'key': np.array([k,0,0]), 'mean': np.array([x,.2,.2]),
                         'normal': np.array([0.,0.,1.]), 'sigma': .05,
                         'radius': 1.5, 'point_count': 30}
                        for k,x in enumerate((1.4,2.25,3.75))]
    cross_field = NativeSurfaceScore(native_fixture(cross_cells), cross_components,
                                     np.zeros((1,3)))
    cross = complete_direct7_extrema(cross_field, [(1.5,3.), (3.,4.5)])
    assert cross['slabs'][0]['best']['native_pairs'] == 3
    assert cross['boundaries'][0]['left_native_pairs'] == 3
    assert cross['boundaries'][0]['right_native_pairs'] == 2
    assert abs(cross['boundaries'][0]['jump_right_minus_left']) > 1e-6
    assert abs(cross['best_normal_shift_m']) > 1e-5
    assert cross['best_score'] > cross['best_plane_score']
    audit['H1_cross_voxel_complete_objective'] = cross


def check():
    audit = {}
    native, components, source = fixture()
    R = np.eye(3); t = np.zeros(3)
    h1 = H1Objective(native, components, source, t, R)
    z = np.array([.015, -.01, .012, .001, -.0005, .0003])
    f, g, _, diag = h1(z)
    assert diag['native_pairs'] == 4
    audit['H1_6d'] = derivative_audit(h1, z)
    assert audit['H1_6d']['objective_gradient_fd_max_error'] < 1e-6
    assert audit['H1_6d']['gradient_jacobian_vs_cost_hessian_relative_frobenius'] < 1e-6
    h1_native = H1Objective(native, [], source, t, R, geometric=False)
    assert h1_native(z)[0] != f
    h2 = H2Objective(native, components, source, t, R)
    frozen = h2.freeze(z)
    assert frozen.info['native_pairs'] == 4 and frozen.info['plane_terms'] == 4
    audit['H2_frozen_6d'] = derivative_audit(frozen, z)
    assert audit['H2_frozen_6d']['objective_gradient_fd_max_error'] < 1e-6
    assert audit['H2_frozen_6d']['gradient_jacobian_vs_cost_hessian_relative_frobenius'] < 1e-6
    ids = h2.associations(np.array([[.1, .1, .1], [1.6, .1, .1]]))
    assert ids[0, 0] == 0 and ids[1, 2] == 0
    assert np.sum(ids >= 0) == 2
    fallback = H2Objective(native, [], source, t, R)
    assert fallback.freeze(z).info['plane_terms'] == 0
    assert np.isfinite(fallback.full_cost(z)[0])
    sparse = H2Objective(native, [], source + 30., t, R)
    assert sparse.full_cost(np.zeros(6))[0] == 2.
    assert sparse.solve(max_outer=2)['status'] == 'gradient_tolerance'
    # Moving a Seed-covered point out of all DIRECT7 cells cannot reduce F2.
    coverage_loss = np.array([4., 0., 0., 0., 0., 0.])
    assert np.isinf(h2.full_cost(coverage_loss)[0])
    # This is an association boundary, so the across-boundary finite
    # difference is intentionally *not* compared with either local gradient.
    boundary_native = {'gauss_d1': -1., 'gauss_d2': 1.,
                       'gaussian_cells': [{'key': [0, 0, 0], 'mean': [1.4, .2, .2],
                                           'inverse_covariance_row_major': np.diag([.2, 4., 4.]).ravel().tolist(),
                                           'point_count': 12}], 'point_support': []}
    boundary = H1Objective(boundary_native, [], np.array([[3., .2, .2]]),
                           np.zeros(3), np.eye(3), geometric=False)
    zl = np.array([-1e-7, 0., 0., 0., 0., 0.])
    zr = -zl
    fl, gl, _, dl = boundary(zl)
    fr, gr, _, dr = boundary(zr)
    assert dl['native_pairs'] == 1 and dr['native_pairs'] == 0 and fl < fr
    audit['DIRECT7_boundary'] = {'left_cost': fl, 'right_cost': fr,
                                  'jump': fr-fl, 'left_local_gradient_x': float(gl[0]),
                                  'right_local_gradient_x': float(gr[0]),
                                  'classification': 'piecewise_discontinuous_membership'}

    flat = profile([0., 0., 0.], np.diag([1., 1., 4.]),
                   [0., 0., 0.], [0., 0., 1.], [.2, 0., 0.])
    assert abs(flat['normal_stationary_m']) < 1e-12
    assert abs(flat['r_m'][np.argmax(flat['modulated'])]) < 1e-12
    shifted = profile([0., 0., .1], np.diag([1., 1., 4.]),
                      [0., 0., 0.], [0., 0., 1.], [0., 0., 0.])
    assert 0. < shifted['normal_stationary_m'] < .1
    assert abs(shifted['r_m'][np.argmax(shifted['modulated'])] - shifted['normal_stationary_m']) < .0005
    outside = profile([0., 0., .1], np.diag([1., 1., 4.]),
                      [0., 0., 0.], [0., 0., 1.], [1.6, 0., 0.])
    assert outside['taper'] == 0. and abs(outside['normal_stationary_m'] - .1) < 1e-12
    n = np.array([1., 0., 1.]) / np.sqrt(2)
    rotated = profile(.1*n, np.eye(3)*3, np.zeros(3), n, np.zeros(3))
    assert 0. < rotated['normal_stationary_m'] < .1
    corner = [profile(.05*n0, np.eye(3)*3, np.zeros(3), n0, np.zeros(3))
              for n0 in (np.array([1., 0., 0.]), np.array([0., 1., 0.]))]
    assert all(0. < q['normal_stationary_m'] < .05 for q in corner)
    Ccorr = np.array([[4., 0., 2.], [0., 6., 0.], [2., 0., 9.]])
    mu = np.array([.2, 0., .08]); c = np.zeros(3); nflat = np.array([0., 0., 1.])
    extrema = full_extremum(mu, Ccorr, c, nflat)
    best = extrema[0]
    assert best['gradient_norm'] < 1e-6 and best['normal_residual_m'] > 0.
    at = np.array([.25, 0., .06])
    product, grad = product_gradient(at, mu, Ccorr, c, nflat)
    native_score = np.exp(-.5*((at-mu) @ Ccorr @ (at-mu)))
    native_gradient = -native_score*(Ccorr @ (at-mu))
    taper_tangent = grad[:2] - (product/native_score)*native_gradient[:2]
    assert np.linalg.norm(taper_tangent) > 1e-5
    fixed_tangent = profile(mu, Ccorr, c, nflat, np.array([best['xyz_m'][0], best['xyz_m'][1], 0.]))
    assert abs(best['normal_residual_m'] - fixed_tangent['normal_stationary_m']) < 1e-5
    audit['H1_offset_correlated_full_product'] = {'best_stationary_xyz_m': best['xyz_m'],
        'best_score': best['score'], 'best_normal_residual_m': best['normal_residual_m'],
        'normal_stationary_at_best_tangent_m': fixed_tangent['normal_stationary_m'],
        'taper_tangential_gradient_at_probe': taper_tangent.tolist(),
        'all_stationary_candidates': extrema}
    compact_mu = np.array([.5, 0., .08]); compact_C = np.diag([8., 8., 15.])
    compact = full_extremum(compact_mu, compact_C, c, nflat, radius=.3)
    at_native, native_grad = product_gradient(compact_mu, compact_mu, compact_C,
                                               c, nflat, radius=.3)
    plane_best, _ = product_gradient(np.array([.5, 0., 0.]), compact_mu,
                                      compact_C, c, nflat, radius=.3)
    assert abs(at_native-1.) < 1e-12 and np.linalg.norm(native_grad) < 1e-12
    assert at_native > plane_best and abs(compact[0]['score']-1.) < 1e-8
    audit['H1_compact_finite_support'] = {'radius_m': .3,
        'certified_global_max_xyz_m': compact_mu.tolist(),
        'global_max_score': at_native, 'best_on_plane_score': plane_best,
        'normal_shift_m': .08, 'numerical_best': compact[0]}

    density = {}
    density_scores = []
    for side in (7, 13):
        points = np.array([[x, y, .2] for x in np.linspace(.1, 1.1, side)
                           for y in np.linspace(.1, 1.1, side)])
        fitted, stats = build_components(points)
        assert len(fitted) == 1 and stats['accepted_components'] == 1
        density_native = native_fixture([native_cell([0,0,0], [.6,.6,.2], np.diag([4.,4.,9.]))])
        density_source = np.array([[.6,.6,.25]])
        density_h1 = H1Objective(density_native, fitted, density_source,
                                 np.zeros(3), np.eye(3))
        score = -density_h1(np.zeros(6))[0]
        density_scores.append(score)
        density[f'{side}x{side}'] = {'map_points': len(points),
                                   'accepted_components': len(fitted),
                                   'sigma_m': fitted[0]['sigma'],
                                   'full_h1_score_at_fixed_probe': score}
    assert abs(density_scores[0]-density_scores[1]) < 1e-12
    audit['sampling_density'] = density
    xy = [(x, y) for x in np.linspace(.1, .9, 9) for y in np.linspace(.1, .9, 9)]
    layers = np.asarray([[x, y, height] for height in (.2, .22) for x, y in xy])
    rejected, counts = build_components(layers)
    assert not rejected and counts['ambiguous_multilayer_components'] == 1
    sparse_points = np.array([[.1, .1, .2], [.3, .1, .2], [.1, .3, .2]])
    sparse_components, sparse_stats = build_components(sparse_points)
    assert not sparse_components
    fallback_native = native_fixture([native_cell([0,0,0], [.3,.3,.2], np.diag([4.,4.,9.]))])
    fallback_source = np.array([[.25,.25,.21]])
    double_h1 = H1Objective(fallback_native, rejected, fallback_source,
                            np.zeros(3), np.eye(3))
    sparse_h1 = H1Objective(fallback_native, sparse_components, fallback_source,
                            np.zeros(3), np.eye(3))
    native_h1 = H1Objective(fallback_native, [], fallback_source,
                            np.zeros(3), np.eye(3), geometric=False)
    fallback_score = native_h1(np.zeros(6))[0]
    assert double_h1(np.zeros(6))[0] == fallback_score
    assert sparse_h1(np.zeros(6))[0] == fallback_score
    audit['map_support'] = {'double_layer_components': len(rejected),
                            'double_layer_abstentions': counts['ambiguous_multilayer_components'],
                            'sparse_components': len(sparse_components),
                            'sparse_below_min': sparse_stats['below_min_points'],
                            'native_fallback_cost': fallback_score,
                            'double_layer_h1_cost': double_h1(np.zeros(6))[0],
                            'sparse_h1_cost': sparse_h1(np.zeros(6))[0]}

    h1_geometry_matrix(audit)

    def quadratic(q):
        value = (q[0] - .1)**2
        grad = np.zeros(6); grad[0] = 2*(q[0]-.1)
        return value, grad, np.zeros((6, 6)), {'association_signature': 'fixed'}
    bounds = np.array([[-1., 1.]]*6)
    result = minimize(quadratic, bounds, settings=LMSettings(max_iterations=20))
    assert result['rejected_steps'] >= 1
    assert all(row['actual_decrease'] > 0 for row in result['history'] if row['accepted'])
    assert result['cost'] < .01
    h1_fit = h1.solve(LMSettings(max_iterations=4))
    assert h1_fit['history'] and all('ratio' in r for r in h1_fit['history'])
    assert all('gradient_scaled' in r and 'curvature_sha256' in r for r in h1_fit['history'])
    h2_fit = h2.solve(LMSettings(max_iterations=4), max_outer=2)
    assert all(q['trial_cost'] < q['cost'] for q in h2_fit['history'] if q['accepted'])
    this_file = Path(__file__)
    profile_file = this_file.with_name('profile_h1.py')
    return {'classification': 'SYNTHETIC_ONLY', 'result': 'PASS',
            'scope': 'deterministic FA3 mathematical probes; no real data',
            'provenance': {'script_sha256': hashlib.sha256(this_file.read_bytes()).hexdigest(),
                           'profile_sha256': hashlib.sha256(profile_file.read_bytes()).hexdigest(),
                           'numpy_version': np.__version__, 'scipy_version': scipy.__version__},
            'audit': audit}


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, help='optional structured audit JSON path')
    args = parser.parse_args()
    report = check()
    rendered = json.dumps(report, indent=2) + '\n'
    if args.output:
        args.output.write_text(rendered)
        print(args.output)
    else:
        print(rendered)
