#!/usr/bin/env python3
"""Compare same-Header LiDAR prior, match and posterior yaw to offline GT."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
from score_common import GT, read, stamp


def metrics(x):
    x = np.asarray(x)
    return {'n': int(x.size), 'rmse_deg': float(np.sqrt(np.mean(x*x))),
            'p95_abs_deg': float(np.percentile(abs(x), 95)),
            'mean_deg': float(np.mean(x))}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trace', type=Path)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--legacy-euler-pi-wrap', action='store_true',
                    help='Repair the first research trace Euler representation using offline GT')
    a = ap.parse_args()
    g = read(GT, '/flyeagle/ground_truth', 'geometry_msgs/msg/PoseStamped')
    tg = np.array([stamp(m.header) for m in g])
    p = np.array([[m.pose.position.y, m.pose.position.x, -m.pose.position.z] for m in g])
    q = Rotation.from_euler('z', 90, degrees=True) * Rotation.from_quat(
        [[m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
          m.pose.orientation.w] for m in g])
    p -= q.apply([1.5, 0, .31])
    v = np.gradient(p, tg, axis=0)
    speed = np.linalg.norm(v[:, :2], axis=1)
    yaw = np.unwrap(q.as_euler('xyz')[:, 2])
    curvature = abs(np.gradient(yaw, tg)) / np.maximum(speed, .5)
    d = np.genfromtxt(a.trace, delimiter=',', names=True)
    d = d[(d['accepted'] == 1) & (d['stamp_ns']*1e-9 >= tg[0]) &
          (d['stamp_ns']*1e-9 <= tg[-1])]
    t = d['stamp_ns'] * 1e-9
    gt_yaw = Slerp(tg, q)(t).as_euler('xyz')[:, 2]
    sp, cv = np.interp(t, tg, speed), np.interp(t, tg, curvature)
    groups = {'all': np.ones(len(t), bool), 'high_bend': (sp >= 25) & (cv >= .005),
              'high_straight': (sp >= 25) & (cv < .005), 'low': sp < 10}
    out = {}
    for name, mask in groups.items():
        out[name] = {}
        corrected = {}
        for field in ('prior_yaw_rad', 'match_yaw_rad', 'posterior_yaw_rad'):
            e = (np.rad2deg(d[field][mask] - gt_yaw[mask]) + 180) % 360 - 180
            if a.legacy_euler_pi_wrap:
                e = (e + 90) % 180 - 90
            corrected[field] = e
            out[name][field] = metrics(e)
        correction = corrected['posterior_yaw_rad'] - corrected['prior_yaw_rad']
        out[name]['actual_correction'] = metrics(correction)
        out[name]['gain_yaw_median'] = float(np.median(d['K_yaw_yaw'][mask]))
        out[name]['bgz_delta_abs_p95'] = float(np.percentile(abs(
            d['posterior_bgz'][mask] - d['prior_bgz'][mask]), 95))
    a.out.write_text(json.dumps(out, indent=2))
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    main()
