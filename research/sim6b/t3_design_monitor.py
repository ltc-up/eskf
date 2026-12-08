#!/usr/bin/env python3
"""Offline calibration and detection check for the signed whitened CUSUM monitor.

Uses event traces of detector-off replays. The monitor is emulated open-loop:
same normalisation and CUSUM recursion intended for LidarObservationManager.
"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import sim6b_common as C

LEVER = np.array([1.465, -0.172, 0.353])
CH = ['body_x', 'body_y', 'body_z', 'roll', 'pitch', 'yaw']


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


def load_run(run):
    """Return event times (relative to first LIDAR header), whitened body innovations."""
    tP, Pm, Qm = load_state_trace_p(run / 'state_trace.csv')
    rows = [r for r in csv.DictReader(open(run / 'event_trace.csv'))
            if r['source'] == 'LIDAR']
    t0 = int(rows[0]['event_stamp_ns'])
    H = np.zeros((6, 15))
    H[0:3, 0:3] = np.eye(3)
    H[3:6, 6:9] = np.eye(3)
    ts, nus, accepted = [], [], []
    for r in rows:
        t = int(r['event_stamp_ns']) * 1e-9
        k = int(np.argmin(np.abs(tP - t)))
        P = Pm[k]
        Rm = np.array([float(r[f'R{i}']) for i in range(6)])
        if not np.all(np.isfinite(Rm)) or not np.all(np.isfinite(P)):
            continue
        R = np.diag(Rm)
        Rrot = quat_to_rot(Qm[k])
        Hl = H.copy()
        Hl[0:3, 6:9] = Rrot @ skew(LEVER)
        S = Hl @ P @ Hl.T + R
        rv = np.array([float(r[f'innovation{i}']) for i in range(6)])
        try:
            L = np.linalg.cholesky(S)
        except np.linalg.LinAlgError:
            continue
        B = np.zeros((6, 6))
        B[0:3, 0:3] = Rrot.T
        B[3:6, 3:6] = np.eye(3)
        Lb = np.linalg.cholesky(B @ S @ B.T)
        ts.append((int(r['event_stamp_ns']) - t0) * 1e-9)
        nus.append(np.linalg.solve(Lb, B @ rv))
        accepted.append(int(r['accepted']))
    return np.array(ts), np.array(nus), np.array(accepted)


def load_state_trace_p(path):
    with open(path) as f:
        r = csv.reader(f)
        header = next(r)
        rows = np.array([[float(v) for v in row] for row in r])
    idx = {n: i for i, n in enumerate(header)}
    t = rows[:, idx['stamp_ns']] * 1e-9
    P = np.zeros((len(rows), 15, 15))
    for i in range(15):
        for j in range(15):
            P[:, i, j] = rows[:, idx[f'P{i}_{j}']]
    q = np.column_stack([rows[:, idx[k]] for k in ('qx', 'qy', 'qz', 'qw')])
    return t, P, q


def quat_to_rot(q):
    from scipy.spatial.transform import Rotation
    return Rotation.from_quat(q).as_matrix()


def ewma_center(ts, z, tau_s=60., clip=3., gap_s=0.5):
    """Subtract a slowly adapting per-channel mean, robust to isolated spikes.

    The mean lives out a real anomaly only at dt/tau, so a 10 s bias keeps
    most of its amplitude. Nothing here uses GT or the future.
    """
    n, m = z.shape
    u = np.zeros_like(z)
    mean = np.zeros(m)
    for i in range(n):
        if i and ts[i] - ts[i - 1] > gap_s:
            # Condition changes across interruptions; re-seed from this frame.
            mean = z[i].copy()
        dev = np.clip(z[i] - mean, -clip, clip)
        dt = 0.1 if i == 0 else min(ts[i] - ts[i - 1], 0.5)
        alpha = min(1., dt / tau_s)
        mean = mean + alpha * dev
        u[i] = z[i] - mean
    return u


def cusum(ts, u, k, gap_s=0.5):
    """Two-sided CUSUM on z-scores; returns g+ and g- arrays, reset across gaps."""
    n, m = u.shape
    gp = np.zeros((n, m))
    gn = np.zeros((n, m))
    for i in range(n):
        if i and ts[i] - ts[i - 1] > gap_s:
            sp = np.zeros(m)
            sn = np.zeros(m)
        elif i:
            sp = gp[i - 1]
            sn = gn[i - 1]
        else:
            sp = np.zeros(m)
            sn = np.zeros(m)
        gp[i] = np.maximum(0., sp + u[i] - k)
        gn[i] = np.maximum(0., sn - u[i] - k)
    return gp, gn


def stats(u):
    return {'mean': u.mean(axis=0).round(3).tolist(),
            'std': u.std(axis=0).round(3).tolist(),
            'p99': np.percentile(np.abs(u), 99, axis=0).round(2).tolist(),
            'max': np.abs(u).max(axis=0).round(2).tolist()}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--calib', type=Path,
                    default=C.SIM6B / 'replays/baseline_200s')
    ap.add_argument('--calib-split', type=float, default=100.,
                    help='seconds: calibration < split, validation >= split')
    ap.add_argument('--runs', type=Path, nargs='*', default=None)
    ap.add_argument('--k', type=float, default=0.6)
    ap.add_argument('--h', type=float, default=4.)
    ap.add_argument('--center', choices=['none', 'ewma'], default='ewma')
    ap.add_argument('--tau', type=float, default=60.)
    ap.add_argument('--scale-clip', type=float, default=6.)
    ap.add_argument('--out', type=Path, default=C.SIM6B / 't3_monitor_design.json')
    args = ap.parse_args()

    ts, nu, acc = load_run(args.calib)
    cal = ts < args.calib_split
    val = ts >= args.calib_split
    sigma = nu[cal].std(axis=0)       # calibration split only
    sigma = np.maximum(sigma, 1e-9)
    zs = nu / sigma
    u = ewma_center(ts, zs, args.tau) if args.center == 'ewma' else zs
    gp, gn = cusum(ts, u, args.k)
    gmax = np.maximum(gp, gn)
    report = {'calib_run': str(args.calib), 'k': args.k, 'h': args.h,
              'center': args.center, 'tau': args.tau,
              'sigma': sigma.round(4).tolist(),
              'n_cal': int(cal.sum()), 'n_val': int(val.sum()),
              'zstats_cal': stats(zs[cal]), 'zstats_val': stats(zs[val]),
              'ustats_cal': stats(u[cal]), 'ustats_val': stats(u[val]),
              'cusum_max_cal': gmax[cal].max(axis=0).round(2).tolist(),
              'cusum_max_val': gmax[val].max(axis=0).round(2).tolist(),
              'channels': CH, 'runs': {}}
    for run in args.runs or []:
        if not (run / 'event_trace.csv').is_file():
            continue
        t2, nu2, acc2 = load_run(run)
        z2 = nu2 / sigma
        u2 = ewma_center(t2, z2, args.tau) if args.center == 'ewma' else z2
        p2, n2 = cusum(t2, u2, args.k)
        g2 = np.maximum(p2, n2)
        alarm = g2.max(axis=1) > args.h
        report['runs'][run.name] = {
            'n': int(len(t2)), 'n_alarm': int(alarm.sum()),
            'first_alarm_s': None if not alarm.any() else float(t2[np.argmax(alarm)]),
            'first_alarm_ch': None if not alarm.any() else
            CH[int(np.argmax(g2[alarm][0]))],
            'max_cusum': g2.max(axis=0).round(2).tolist(),
            'max_z': np.abs(u2).max(axis=0).round(2).tolist(),
            'n_rejected': int((acc2 == 0).sum()),
            'alarm_times_s': t2[alarm][:10].round(2).tolist(),
        }
    args.out.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
