"""Faithful optimizer transcription from udf_t8_cached.py, using the FA1-pinned field."""
import time
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation
from historical_audit import udf_field_impl_snapshot as impl


def optimize(src, field, p0, R0):
    qtime = [0.0]
    calls = [0]

    def obj(x):
        dr = Rotation.from_rotvec(x[3:])
        R = dr.as_matrix() @ R0
        tr = p0 + x[:3]
        y = src @ R.T + tr
        t0 = time.perf_counter()
        d, g = field.query(y)
        qtime[0] += (time.perf_counter() - t0) * 1000
        calls[0] += 1
        active = d < 1.0
        rho = np.where(active, .5 * d * d, 1.0 * (d - .5))
        der = np.where(active, d, 1.0)[:, None] * g
        gt = der.mean(0)
        local = (src @ R0.T) @ dr.as_matrix().T
        gw = np.cross(local, der).mean(0)
        gr = impl.so3_left_jac(x[3:]).T @ gw
        return float(rho.mean()), np.r_[gt, gr]

    t0 = time.perf_counter()
    opt = minimize(
        obj, np.zeros(6), method="L-BFGS-B", jac=True,
        bounds=[(-1.5, 1.5)] * 3 + [(-.08, .08)] * 3,
        options={"maxiter": 60, "ftol": 1e-9, "gtol": 1e-5,
                 "maxls": 20, "maxcor": 10})
    wall = (time.perf_counter() - t0) * 1000
    dr = Rotation.from_rotvec(opt.x[3:])
    R = dr.as_matrix() @ R0
    p = p0 + opt.x[:3]
    q = Rotation.from_matrix(R).as_quat()
    d, _ = field.query(src @ R.T + p)
    return {
        "success": bool(opt.success), "status": int(opt.status),
        "message": str(opt.message), "iterations": int(opt.nit),
        "source_points": len(src),
        "support_fraction_lt_1m": float(np.mean(d < 1.)),
        "cost_mean_huber_m2": float(opt.fun),
        "align_wall_ms": wall, "query_ms": qtime[0],
        "query_evaluations": calls[0], "pose_xyz": p.tolist(),
        "pose_qxyzw": q.tolist(), "delta_xyz_from_seed_m": opt.x[:3].tolist(),
        "delta_rotvec_from_seed_rad": opt.x[3:].tolist(),
    }
