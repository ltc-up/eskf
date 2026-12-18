#!/usr/bin/env python3
"""Score SIM-5B fixed replay outputs on one GT Header grid; no trajectory fit."""
import argparse
import json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

GT = Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
ORIG = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
TOPIC = '/localization/pose_twist_fusion_filter/kinematic_state'

def read(uri, topic, type_name):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while r.has_next():
        _, raw, _ = r.read_next()
        out.append(deserialize_message(raw, get_message(type_name)))
    return out

def stamp(h): return h.stamp.sec + h.stamp.nanosec * 1e-9

def summary(x):
    x = np.asarray(x)
    return {'rmse': float(np.sqrt(np.mean(x*x))), 'p95_abs': float(np.percentile(abs(x), 95)),
            'p99_abs': float(np.percentile(abs(x), 99)), 'max_abs': float(np.max(abs(x))),
            'mean': float(np.mean(x))}

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+', type=Path)
    ap.add_argument('--out', type=Path, required=True)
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
    accel = np.gradient(speed, tg)
    sources = {'SIM1_original': ORIG}
    sources.update({run.name: run / ('ros_outputs' if (run / 'ros_outputs').exists()
                                      else 'output') for run in a.runs})
    all_poses = {}
    mask = np.ones(len(tg), bool)
    for name, uri in sources.items():
        msgs = read(uri, TOPIC, 'nav_msgs/msg/Odometry')
        te = np.array([stamp(m.header) for m in msgs])
        pe = np.array([[m.pose.pose.position.x, m.pose.pose.position.y, m.pose.pose.position.z]
                       for m in msgs])
        qe = Rotation.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                                  m.pose.pose.orientation.z, m.pose.pose.orientation.w]
                                 for m in msgs])
        order = np.argsort(te)
        te, pe, qe = te[order], pe[order], qe[order]
        unique = np.r_[True, np.diff(te) > 1e-6]
        te, pe, qe = te[unique], pe[unique], qe[unique]
        idx = np.searchsorted(te, tg).clip(1, len(te)-1)
        mask &= (tg >= te[0]) & (tg <= te[-1]) & ((te[idx]-te[idx-1]) <= .03)
        all_poses[name] = (te, pe, qe)
    grid = tg[mask]
    gp, gq = p[mask], q[mask]
    sv, cv, av = speed[mask], curvature[mask], accel[mask]
    tangent = v[mask, :2] / np.maximum(np.linalg.norm(v[mask, :2], axis=1)[:, None], 1e-9)
    lateral = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    report = {'common_samples': len(grid), 'start_s': float(grid[0]), 'end_s': float(grid[-1]),
              'grid': 'original GT Header samples valid in every output; no fit; output gap <=30ms',
              'runs': {}}
    masks = {'all': np.ones(len(grid), bool), 'high_bend': (sv >= 25) & (cv >= .005),
             'high_straight': (sv >= 25) & (cv < .005), 'low': sv < 10,
             'accelerate': av > 1, 'brake': av < -1}
    for name, (te, pe, qe) in all_poses.items():
        est = np.column_stack([np.interp(grid, te, pe[:, j]) for j in range(3)])
        er = Slerp(te, qe)(grid)
        d = est - gp
        along = np.sum(d[:, :2] * tangent, axis=1)
        cross = np.sum(d[:, :2] * lateral, axis=1)
        eyaw = (er * gq.inv()).as_euler('xyz', degrees=True)[:, 2]
        eyaw = (eyaw + 180) % 360 - 180
        report['runs'][name] = {}
        for group, chosen in masks.items():
            report['runs'][name][group] = {'n': int(chosen.sum()),
                'xy': summary(np.linalg.norm(d[chosen, :2], axis=1)),
                'longitudinal': summary(along[chosen]), 'lateral': summary(cross[chosen]),
                'yaw_deg': summary(eyaw[chosen])}
    a.out.write_text(json.dumps(report, indent=2))
    print(json.dumps({'common_samples': len(grid),
        'high_bend_n': int(masks['high_bend'].sum()),
        'runs': {k: {'xy_rmse': v['all']['xy']['rmse'],
                     'bend_lat_p95': v['high_bend']['lateral']['p95_abs'],
                     'bend_yaw_p95': v['high_bend']['yaw_deg']['p95_abs']}
                 for k, v in report['runs'].items()}}, indent=2))

if __name__ == '__main__': main()
