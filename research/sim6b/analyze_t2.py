#!/usr/bin/env python3
"""T2: signed/whitened LiDAR innovation statistics on a normal replay."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

import sim6b_common as C

# IMU origin in base coordinates (same as research/sim1/eskf_sim.yaml extrinsics.imu_bosch)
LEVER = np.array([1.465, -0.172, 0.353])


def skew(v):
    return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])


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


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', type=Path, default=C.SIM6A / 'replays/baseline_100s')
    ap.add_argument('--out', type=Path, default=C.SIM6B / 't2_innovation_stats.json')
    args = ap.parse_args()

    tP, Pm, Qm = load_state_trace_p(args.run / 'state_trace.csv')
    with open(args.run / 'event_trace.csv') as f:
        rows = [r for r in csv.DictReader(f) if r['source'] == 'LIDAR']

    gt = C.load_gt()
    nu_all = []
    raw_all = []
    meta = []
    H = np.zeros((6, 15))
    H[0:3, 0:3] = np.eye(3)
    H[3:6, 6:9] = np.eye(3)
    skipped = 0
    for r in rows:
        if int(r['accepted']) != 1:
            skipped += 1
            continue
        t = int(r['event_stamp_ns']) * 1e-9
        k = int(np.argmin(np.abs(tP - t)))
        if abs(tP[k] - t) > 0.15:
            skipped += 1
            continue
        P = Pm[k]
        Rm = np.array([float(r[f'R{i}']) for i in range(6)])
        if not np.all(np.isfinite(Rm)):
            skipped += 1
            continue
        R = np.diag(Rm)
        Rrot = quat_to_rot(Qm[k])
        Hl = H.copy()
        Hl[0:3, 6:9] = Rrot @ skew(LEVER)
        S = Hl @ P @ Hl.T + R
        rvec = np.array([float(r[f'innovation{i}']) for i in range(6)])
        try:
            L = np.linalg.cholesky(S)
        except np.linalg.LinAlgError:
            skipped += 1
            continue
        B = np.zeros((6, 6))
        B[0:3, 0:3] = Rrot.T
        B[3:6, 3:6] = np.eye(3)
        Sb = B @ S @ B.T
        Lb = np.linalg.cholesky(Sb)
        nu = np.linalg.solve(Lb, B @ rvec)
        nu_all.append(nu)
        raw_all.append(rvec)
        # condition
        gp = gt['t']
        j = int(np.argmin(np.abs(gp - t)))
        spd = gt['speed'][j]
        curv = gt['curvature'][j]
        meta.append((spd, curv, float(r['nis']), float(r['frontier_age_ms'])))
    nu_all = np.array(nu_all)
    raw_all = np.array(raw_all)
    meta = np.array(meta)
    labels = ['body_x', 'body_y', 'body_z', 'roll', 'pitch', 'yaw']
    report = {'run': str(args.run), 'n_used': len(nu_all), 'n_skipped': skipped,
              'channels': {}}
    for i, name in enumerate(labels):
        x = nu_all[:, i]
        ac = [float(np.corrcoef(x[:-l], x[l:])[0, 1]) for l in (1, 2, 5, 10)]
        report['channels'][name] = {
            'raw_std_m_or_rad': float(np.std(raw_all[:, i])),
            'nu_mean': float(np.mean(x)), 'nu_std': float(np.std(x)),
            'nu_p01': float(np.percentile(x, 1)), 'nu_p99': float(np.percentile(x, 99)),
            'autocorr_1_2_5_10': ac,
        }
    cond = {}
    for name, m in (('all', np.ones(len(nu_all), bool)),
                    ('high', meta[:, 0] >= 25), ('high_bend', (meta[:, 0] >= 25) & (meta[:, 1] >= .005)),
                    ('high_straight', (meta[:, 0] >= 25) & (meta[:, 1] < .005))):
        if m.sum() < 10:
            continue
        cond[name] = {'n': int(m.sum()),
                      'mean': np.mean(nu_all[m], axis=0).round(3).tolist(),
                      'std': np.std(nu_all[m], axis=0).round(3).tolist(),
                      'nis_mean': float(np.mean(meta[m, 2])),
                      'age_ms_mean': float(np.mean(meta[m, 3]))}
    report['conditions'] = cond
    report['nis_mean'] = float(np.mean(meta[:, 2]))
    report['nis_p95'] = float(np.percentile(meta[:, 2], 95))
    report['raw_innovation_mean'] = raw_all.mean(axis=0).round(4).tolist()
    report['raw_innovation_std'] = raw_all.std(axis=0).round(4).tolist()
    args.out.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
