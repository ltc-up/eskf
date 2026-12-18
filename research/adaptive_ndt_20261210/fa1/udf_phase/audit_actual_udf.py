#!/usr/bin/env python3
"""FA1 audit of the actual external T8 UDF implementation.
Runs synthetic point-set and sampled-plane checks; writes machine-readable output.
"""
from __future__ import annotations
import csv, hashlib, importlib.util, json, sys
from pathlib import Path
import numpy as np

REFERENCE_IMPL = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_t8_udf_u1_2026-12-11/udf/udf_field_impl.py")
IMPL = Path(__file__).resolve().parents[1] / "historical_audit/udf_field_impl_snapshot.py"
OUT = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results")
sys.path.insert(0, str(IMPL.parent))
import udf_field_impl_snapshot as impl

def main():
    OUT.mkdir(parents=True, exist_ok=True)
    # Target and source are exactly identical samples on an ideal plane.
    axis = np.arange(-4.0, 4.00001, 0.8)
    xx, yy = np.meshgrid(axis, axis, indexing="ij")
    points = np.column_stack((xx.ravel(), yy.ravel(), np.zeros(xx.size)))
    phases = {
        "U0": (0., 0., 0.), "U1": (.25, 0., 0.), "U2": (0., .25, 0.),
        "U3": (.25, .25, 0.), "U4": (.25, .25, .25),
    }
    zs = np.linspace(-.5, .5, 1001)
    curve_rows, summary = [], []
    for name, phase in phases.items():
        h = .5
        lo = np.array([-5., -5., -2.]) + np.asarray(phase)
        hi = np.array([5., 5., 2.]) + np.asarray(phase)
        field = impl.UDF(points, lo, hi, h)
        values = []
        for z in zs:
            q = points.copy()
            q[:, 2] += z
            d, _ = field.query(q)
            values.append(float(np.mean(.5 * d * d)))
        values = np.asarray(values)
        imin = int(np.argmin(values))
        tol = max(1e-12, abs(float(values[imin])) * 1e-8)
        mins = zs[values <= values[imin] + tol]
        d_at_surface, _ = field.query(points)
        # Exact point-set distance is zero at the original source/target samples.
        exact = float(np.mean(np.min(np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2), axis=1)))
        summary.append({
            "phase": name, "grid_phase_m": list(phase),
            "argmin_shift_z_m": float(zs[imin]),
            "near_minimum_interval_z_m": [float(mins[0]), float(mins[-1])],
            "cost_at_true_surface_mean_half_d2_m2": float(values[500]),
            "minimum_mean_half_d2_m2": float(values[imin]),
            "exact_pointset_mean_distance_at_true_surface_m": exact,
            "max_interpolated_distance_at_source_samples_m": float(np.max(d_at_surface)),
            "source_samples": int(len(points)), "grid_shape": field.shape.tolist(),
            "grid_dtype": str(field.grid.dtype), "grid_spacing_m": h,
        })
        for z, val in zip(zs, values):
            curve_rows.append({"scenario": "grid_phase", "phase": name, "plane_position_m": "", "z_shift_m": float(z), "mean_half_d2_m2": float(val)})
    # Reproduce the documented plane-position counterexample with the actual class.
    # The map and source samples are identical; only their plane coordinate changes.
    position_rows = []
    for a in (.1, .2, .3, .4):
        p = np.column_stack((xx.ravel(), yy.ravel(), np.full(xx.size, a)))
        field_a = impl.UDF(p, np.array([-5., -5., -2.]), np.array([5., 5., 2.]), .5)
        vals = []
        for z in zs:
            d, _ = field_a.query(p + np.array([0., 0., z]))
            vals.append(float(np.mean(.5 * d * d)))
        vals = np.asarray(vals)
        imin = int(np.argmin(vals))
        exact_cost = float(np.mean(.5 * np.min(np.linalg.norm(p[:, None, :] - p[None, :, :], axis=2), axis=1)))
        position_rows.append({
            "plane_position_m": a, "best_normal_shift_m": float(zs[imin]),
            "true_position_cost_mean_half_d2_m2": float(vals[500]),
            "minimum_mean_half_d2_m2": float(vals[imin]),
            "exact_pointset_cost_at_true_pose_m2": exact_cost,
            "max_interpolated_distance_at_source_samples_m": float(np.max(field_a.query(p)[0])),
            "samples": int(len(p)), "grid_spacing_m": .5,
        })
        for z, val in zip(zs, vals):
            curve_rows.append({"scenario": "plane_position", "phase": "U0", "plane_position_m": a,
                               "z_shift_m": float(z), "mean_half_d2_m2": float(val)})

    # Audit analytic trilinear derivative against finite differences, away from cell faces.
    phase = phases["U3"]
    f = impl.UDF(points, np.array([-5., -5., -2.]) + phase,
                 np.array([5., 5., 2.]) + phase, .5)
    rng = np.random.default_rng(9012)
    q = rng.uniform([-3.7, -3.7, -1.7], [3.7, 3.7, 1.7], (500, 3))
    u = (q - f.lo) / f.h
    q += (rng.uniform(.1, .9, q.shape) - u % 1.) * f.h * .03
    d, g = f.query(q)
    eps = 1e-5
    fd = np.column_stack([(f.query(q + np.eye(3)[k] * eps)[0] -
                           f.query(q - np.eye(3)[k] * eps)[0]) / (2 * eps)
                          for k in range(3)])
    grad_err = np.abs(fd - g)
    # Isolate float32 grid-storage error at sampled vertices from interpolation error.
    from scipy.spatial import cKDTree
    tree = cKDTree(points)
    rng_cache = np.random.default_rng(881)
    idx = np.column_stack([rng_cache.integers(1, int(n)-2, 500) for n in f.shape])
    vertices = f.lo + idx * f.h
    exact_vertex = np.minimum(tree.query(vertices, k=1, workers=1)[0], f.dmax)
    stored_vertex, _ = f.query(vertices)
    cache_abs_err = np.abs(stored_vertex - exact_vertex)
    result = {
        "implementation_snapshot": str(IMPL), "implementation_sha256": hashlib.sha256(IMPL.read_bytes()).hexdigest(),
        "original_external_implementation": str(REFERENCE_IMPL),
        "original_external_sha256": hashlib.sha256(REFERENCE_IMPL.read_bytes()).hexdigest() if REFERENCE_IMPL.exists() else None,
        "definition": "distance to exact frozen ROI points at grid vertices, float32 storage, trilinear interpolation, 4m truncation",
        "pointset_plane_phase_sweep": summary,
        "plane_position_counterexample": position_rows,
        "float32_vertex_storage_error_m": {
            "queries": int(len(vertices)), "max_abs_error": float(np.max(cache_abs_err)),
            "p99_abs_error": float(np.percentile(cache_abs_err, 99)),
        },
        "gradient_check": {
            "queries": len(q), "finite_difference_epsilon_m": eps,
            "max_abs_error": float(np.max(grad_err)),
            "p99_abs_error": float(np.percentile(grad_err, 99)),
            "max_relative_error_using_1e-8_floor": float(np.max(grad_err / np.maximum(np.abs(fd), 1e-8))),
            "note": "Trilinear gradients are piecewise constant derivatives; checks exclude designed cell-face singularities only approximately."
        }
    }
    (OUT / "udf_interpolation_audit.json").write_text(json.dumps(result, indent=2))
    with (OUT / "udf_plane_phase_curve.csv").open("w", newline="") as fcsv:
        w = csv.DictWriter(fcsv, fieldnames=["scenario", "phase", "plane_position_m", "z_shift_m", "mean_half_d2_m2"])
        w.writeheader(); w.writerows(curve_rows)
    print(json.dumps(result, indent=2))

if __name__ == "__main__":
    main()
