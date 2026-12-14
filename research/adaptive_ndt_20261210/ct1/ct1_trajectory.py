#!/usr/bin/env python3
"""Causal, fixed-lag trajectory readout for the CT1 ESKF overlay.

The implementation works on timestamped posterior samples only.  It never
reads a future row, and replay revisions must be supplied as a new cache
version by the caller.  SGal(3) is intentionally not represented here: this
module fits the projected SE(3) pose and derives translation velocity from
that same curve.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Iterable

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Pose:
    stamp_ns: int
    p: np.ndarray
    q_xyzw: np.ndarray
    v: np.ndarray
    event_id: int
    version: int = 0
    covariance: np.ndarray | None = None
    information: np.ndarray | None = None


@dataclass(frozen=True)
class Query:
    stamp_ns: int
    p: np.ndarray
    q_xyzw: np.ndarray
    v: np.ndarray
    latest_event_id: int
    history_start_ns: int
    sample_count: int
    fit_window_s: float
    lag_s: float
    propagation_s: float = 0.0


def covariance_information(covariance: np.ndarray | None) -> np.ndarray:
    """CT1 metric precision with the disclosed reproduction Sigma0."""
    cov = np.diag([1e-4]*3 + [25e-6]*3)
    if covariance is not None:
        cov += np.asarray(covariance, dtype=float).reshape(6, 6)
    cov = 0.5*(cov+cov.T)
    eig, vec = np.linalg.eigh(cov)
    cov = (vec*np.maximum(eig, 1e-9)) @ vec.T
    return np.linalg.inv(cov)


def _continuous_quaternions(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float).copy()
    for i in range(1, len(q)):
        if np.dot(q[i - 1], q[i]) < 0:
            q[i] *= -1
    return q


def _pose_arrays(samples: list[Pose]):
    t = np.array([(s.stamp_ns - samples[0].stamp_ns) * 1e-9 for s in samples])
    p = np.stack([s.p for s in samples])
    q = _continuous_quaternions(np.stack([s.q_xyzw for s in samples]))
    return t, p, Rotation.from_quat(q)


def _window(samples: Iterable[Pose], now_ns: int, lag_s: float, window_s: float):
    # The latest sample is explicitly bounded by the causal visibility time.
    visible = [s for s in samples if s.stamp_ns <= now_ns]
    if not visible:
        return [], now_ns - int(lag_s * 1e9)
    visible.sort(key=lambda s: (s.stamp_ns, s.event_id))
    # Equal timestamps retain the last state version visible at this query.
    dedup: dict[int, Pose] = {}
    for s in visible:
        dedup[s.stamp_ns] = s
    visible = list(dedup.values())
    query_ns = now_ns - int(lag_s * 1e9)
    start_ns = query_ns - int(window_s * 1e9)
    return [s for s in visible if start_ns <= s.stamp_ns <= now_ns], query_ns


def _polyfit(samples: list[Pose], now_ns: int, lag_s: float, window_s: float,
             degree: int, weighted: bool = False, curvature_lambda: float = 0.0,
             damping: float = 0.0, huber_delta: float = 4.0) -> Query | None:
    support, query_ns = _window(samples, now_ns, lag_s, window_s)
    if len(support) < degree + 1 or support[-1].stamp_ns < now_ns:
        return None
    support_span_ns = support[-1].stamp_ns - support[0].stamp_ns
    required_span_ns = int((window_s + lag_s) * 1e9)
    # Discrete samples cannot be expected to land exactly on the requested
    # left boundary. Permit one native sampling interval of quantization.
    sample_period_ns = int(np.median(np.diff([s.stamp_ns for s in support]))) if len(support) > 1 else 0
    if support_span_ns < required_span_ns - sample_period_ns:
        return None
    t_ns = np.array([s.stamp_ns for s in support], dtype=np.int64)
    center_ns = (query_ns - int(window_s * 1e9) + now_ns) // 2
    half_s = (window_s + lag_s) / 2
    u = (t_ns - center_ns) * 1e-9 / half_s
    uq = (query_ns - center_ns) * 1e-9 / half_s
    # Translate into the first pose's local SE(3) chart; quaternion signs
    # are made continuous before SO(3) logarithms are evaluated.
    p0 = support[0].p
    r0 = Rotation.from_quat(support[0].q_xyzw)
    _, p, rotations = _pose_arrays(support)
    rotvec = (r0.inv() * rotations).as_rotvec()
    y = np.concatenate((p - p0, rotvec), axis=1)
    X = np.vander(u, degree + 1, increasing=True)
    w = np.ones(len(u))
    # Covariance in the input Odometry is [position, small-angle orientation].
    # Apply the reproduction note's Sigma0 and eigen floor before whitening.
    information = []
    for s in support:
        if weighted and s.information is not None:
            information.append(s.information)
            continue
        information.append(covariance_information(s.covariance if weighted else None))
    information = np.asarray(information)
    def normal_system(weights):
        H4 = np.einsum('n,ni,nj,nab->iajb', weights, X, X, information, optimize=False)
        H = H4.reshape((degree+1)*6, (degree+1)*6)
        g = np.einsum('n,ni,nab,nb->ia', weights, X, information, y, optimize=False).reshape(-1)
        if degree >= 2 and curvature_lambda > 0:
            q = np.array([-1.0, -0.5, 0.0, 0.5, 1.0])
            D = np.stack([np.array([0., 0., 2., 6.*x]) for x in q])
            H += curvature_lambda * np.kron(D.T @ D, np.eye(6))
        if damping > 0:
            H += damping*np.eye(H.shape[0])
        return H, g
    for _ in range(3 if weighted else 1):
        lhs, rhs = normal_system(w)
        coef = np.linalg.solve(lhs, rhs).reshape(degree+1, 6)
        if weighted:
            r = y - X @ coef
            residual = np.sqrt(np.maximum(0.0, np.einsum('na,nab,nb->n', r, information, r, optimize=False)))
            w = np.minimum(1.0, huber_delta / np.maximum(residual, 1e-12))
    lhs, rhs = normal_system(w)
    coef = np.linalg.solve(lhs, rhs).reshape(degree + 1, 6)
    b = np.array([uq**i for i in range(degree + 1)])
    db = np.array([0.0] + [i * uq**(i - 1) / half_s for i in range(1, degree + 1)])
    z = coef.T @ b
    p_q = p0 + z[:3]
    v_q = coef[:, :3].T @ db
    q_q = (r0 * Rotation.from_rotvec(z[3:])).as_quat()
    return Query(query_ns, p_q, q_q, v_q,
                 max(s.event_id for s in support), support[0].stamp_ns,
                 len(support), window_s, lag_s)


def ct0(samples: list[Pose], now_ns: int) -> Query | None:
    visible = [s for s in samples if s.stamp_ns <= now_ns]
    if not visible:
        return None
    s = max(visible, key=lambda x: (x.stamp_ns, x.event_id))
    return Query(s.stamp_ns, s.p, s.q_xyzw, s.v, s.event_id, s.stamp_ns,
                 1, 0.0, (now_ns - s.stamp_ns) * 1e-9)


def ct_d(samples: list[Pose], now_ns: int, lag_s: float) -> Query | None:
    target = now_ns - int(lag_s * 1e9)
    visible = sorted((s for s in samples if s.stamp_ns <= now_ns), key=lambda s: s.stamp_ns)
    if not visible or target < visible[0].stamp_ns:
        return None
    ts = np.array([s.stamp_ns for s in visible], dtype=np.int64)
    j = int(np.searchsorted(ts, target, side="right"))
    if j == 0:
        a = b = visible[0]
    elif j >= len(visible):
        a = b = visible[-1]
    else:
        a, b = visible[j - 1], visible[j]
    if a.stamp_ns == b.stamp_ns:
        alpha = 0.0
    else:
        alpha = (target - a.stamp_ns) / (b.stamp_ns - a.stamp_ns)
    p = (1 - alpha) * a.p + alpha * b.p
    v = (1 - alpha) * a.v + alpha * b.v
    qa, qb = a.q_xyzw, b.q_xyzw
    if np.dot(qa, qb) < 0:
        qb = -qb
    # SciPy's Slerp preserves SO(3), including quaternion sign equivalence.
    from scipy.spatial.transform import Slerp
    q = Slerp([0.0, 1.0], Rotation.from_quat(np.stack([qa, qb])))([alpha]).as_quat()[0]
    return Query(target, p, q, v, max(a.event_id, b.event_id), a.stamp_ns,
                 2 if a is not b else 1, 0.0, lag_s)


def ct1(samples: list[Pose], now_ns: int, lag_s: float, window_s: float) -> Query | None:
    # Frozen adaptation of the source notes' explicit reproduction setting:
    # (W,lag)=(0.3,0.2)s; sigma_acc=1m/s^2 gives lambda=256 at h=0.25s.
    # Posterior covariance is not exposed, so pose weights are equal-metric.
    return _polyfit(samples, now_ns, lag_s, window_s, degree=3, weighted=True,
                    curvature_lambda=256.0 if window_s == 0.3 and lag_s == 0.2 else 0.0,
                    damping=1e-8, huber_delta=4.0)


def ct3(samples: list[Pose], now_ns: int, lag_s: float, window_s: float) -> Query | None:
    return _polyfit(samples, now_ns, lag_s, window_s, degree=1, weighted=False)
