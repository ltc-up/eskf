#!/usr/bin/env python3
"""Shared loaders/scoring for SIM-6B fixed-observation replays."""
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

GT = Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
ORIG = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
SIM6A = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-6A')
SIM6B = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-6B')
STATE_TOPIC = '/localization/pose_twist_fusion_filter/kinematic_state'
LIDAR_TOPIC = '/localization/lidar_match'


def read_msgs(uri, topic, type_name):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    out = []
    while r.has_next():
        _, raw, _ = r.read_next()
        out.append(deserialize_message(raw, get_message(type_name)))
    return out


def stamp(h):
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def load_gt():
    msgs = read_msgs(GT, '/flyeagle/ground_truth', 'geometry_msgs/msg/PoseStamped')
    t = np.array([stamp(m.header) for m in msgs])
    # GT frame -> estimate frame mapping from SIM-1 (see SIM1_COORDINATE_CONTRACT).
    p = np.array([[m.pose.position.y, m.pose.position.x, -m.pose.position.z] for m in msgs])
    q = Rotation.from_euler('z', 90, degrees=True) * Rotation.from_quat(
        [[m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z,
          m.pose.orientation.w] for m in msgs])
    p -= q.apply([1.5, 0, .31])
    v = np.gradient(p, t, axis=0)
    speed = np.linalg.norm(v[:, :2], axis=1)
    yaw = np.unwrap(q.as_euler('xyz')[:, 2])
    curvature = abs(np.gradient(yaw, t)) / np.maximum(speed, .5)
    accel = np.gradient(speed, t)
    return dict(t=t, p=p, q=q, v=v, speed=speed, yaw=yaw, curvature=curvature, accel=accel)


def load_state(uri):
    msgs = read_msgs(uri, STATE_TOPIC, 'nav_msgs/msg/Odometry')
    t = np.array([stamp(m.header) for m in msgs])
    p = np.array([[m.pose.pose.position.x, m.pose.pose.position.y,
                   m.pose.pose.position.z] for m in msgs])
    q = Rotation.from_quat([[m.pose.pose.orientation.x, m.pose.pose.orientation.y,
                             m.pose.pose.orientation.z, m.pose.pose.orientation.w]
                            for m in msgs])
    order = np.argsort(t)
    t, p, q = t[order], p[order], q[order]
    unique = np.r_[True, np.diff(t) > 1e-6]
    return t[unique], p[unique], q[unique]


def error_series(gt, state, t_grid):
    """Signed longitudinal/lateral error and XY norm vs GT, interpolated on t_grid."""
    ts, ps, qs = state
    est = np.column_stack([np.interp(t_grid, ts, ps[:, j]) for j in range(3)])
    # GT quantities are only defined inside its span; caller clips.
    gp = np.column_stack([np.interp(t_grid, gt['t'], gt['p'][:, j]) for j in range(3)])
    gv = np.column_stack([np.interp(t_grid, gt['t'], gt['v'][:, j]) for j in range(3)])
    tangent = gv[:, :2] / np.maximum(np.linalg.norm(gv[:, :2], axis=1)[:, None], 1e-9)
    lateral = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    d = est - gp
    along = np.sum(d[:, :2] * tangent, axis=1)
    cross = np.sum(d[:, :2] * lateral, axis=1)
    xy = np.linalg.norm(d[:, :2], axis=1)
    return dict(est=est, gp=gp, along=along, cross=cross, xy=xy, t=t_grid)


def events(uri):
    rows = []
    import csv
    with open(uri) as f:
        for r in csv.DictReader(f):
            rows.append(r)
    return rows
