#!/usr/bin/env python3
"""Evaluate real rosbag2 Odometry and NDT output using preserved ROS Headers."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation


ODOM = '/localization/pose_twist_fusion_filter/kinematic_state'
NDT = '/localization/ndt_pose'
CLOCK = '/clock'


def ns(t):
    return int(t.sec) * 1_000_000_000 + int(t.nanosec)


def quantiles(x):
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    if not x.size:
        return None
    q = np.quantile(x, [0.5, 0.95, 0.99])
    return dict(count=int(x.size), p50=float(q[0]), p95=float(q[1]),
                p99=float(q[2]), maximum=float(np.max(x)))


def load_bag(path, start_ns=None, end_ns=None):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[ODOM, NDT, CLOCK]))
    types = {item.name: get_message(item.type) for item in reader.get_all_topics_and_types()
             if item.name in (ODOM, NDT, CLOCK)}
    odom, ndt, clock = [], [], []
    while reader.has_next():
        topic, raw, record_ns = reader.read_next()
        if topic not in types:
            continue
        msg = deserialize_message(raw, types[topic])
        if topic == CLOCK:
            clock.append((record_ns, ns(msg.clock)))
            continue
        header_ns = ns(msg.header.stamp)
        if (start_ns is not None and header_ns < start_ns) or (
                end_ns is not None and header_ns > end_ns):
            continue
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        row = [ns(msg.header.stamp), record_ns, p.x, p.y, p.z,
               q.x, q.y, q.z, q.w]
        if topic == ODOM:
            v = msg.twist.twist.linear
            w = msg.twist.twist.angular
            row += [v.x, v.y, v.z, w.x, w.y, w.z,
                    msg.pose.covariance[0], msg.pose.covariance[7]]
            odom.append(row)
        else:
            row += [msg.pose.covariance[0], msg.pose.covariance[7]]
            ndt.append(row)
    return np.asarray(odom), np.asarray(ndt), np.asarray(clock)


def evaluate(odom, ndt, clock, output):
    if len(odom) < 2:
        raise RuntimeError('recorded formal Odometry has fewer than two messages')
    out = {}
    stamps = odom[:, 0].astype(np.int64)
    dt = np.diff(stamps) * 1e-9
    out['odom_count'] = len(odom)
    out['ndt_count'] = len(ndt)
    out['duplicate_header'] = int(np.count_nonzero(dt == 0))
    out['reversed_header'] = int(np.count_nonzero(dt < 0))
    out['header_interval_ms'] = quantiles(dt[dt > 0] * 1000)
    out['record_interval_ms'] = quantiles(np.diff(odom[:, 1]) * 1e-6)
    out['header_rate_hz'] = float((len(odom) - 1) / ((stamps[-1] - stamps[0]) * 1e-9))
    q = Rotation.from_quat(odom[:, 5:9])
    v_world = q.apply(odom[:, 9:12])
    dpos = np.diff(odom[:, 2:5], axis=0)
    valid = (dt > 0.002) & (dt < 0.030)
    expected = 0.5 * (v_world[1:] + v_world[:-1]) * dt[:, None]
    residual_body = q[:-1].inv().apply(dpos - expected)
    position_step_body = q[:-1].inv().apply(dpos)
    speed = np.linalg.norm(odom[:, 9:11], axis=1)
    moving = valid & (speed[:-1] > 5.0) & (speed[1:] > 5.0)
    out['moving_pairs'] = int(np.count_nonzero(moving))
    out['lateral_step_mm'] = quantiles(np.abs(position_step_body[moving, 1]) * 1000)
    out['lateral_position_velocity_residual_mm'] = quantiles(
        np.abs(residual_body[moving, 1]) * 1000)
    out['longitudinal_position_velocity_residual_mm'] = quantiles(
        np.abs(residual_body[moving, 0]) * 1000)
    dyaw = (q[:-1].inv() * q[1:]).as_rotvec()
    gyro_expected = 0.5 * (odom[1:, 12:15] + odom[:-1, 12:15]) * dt[:, None]
    out['attitude_angular_rate_residual_mrad'] = quantiles(
        np.linalg.norm((dyaw - gyro_expected)[moving], axis=1) * 1000)
    acc = np.diff(v_world, axis=0) / np.maximum(dt[:, None], 1e-9)
    jerk = np.diff(acc, axis=0) / np.maximum(dt[1:, None], 1e-9)
    jerk_ok = moving[1:] & moving[:-1]
    out['jerk_m_s3'] = quantiles(np.linalg.norm(jerk[jerk_ok], axis=1))
    out['max_lateral_residual_header_ns'] = (
        int(stamps[np.flatnonzero(moving)[np.argmax(np.abs(residual_body[moving, 1]))]])
        if np.any(moving) else None)
    if len(clock) > 1:
        clock_at_odom = np.interp(odom[:, 1], clock[:, 0], clock[:, 1])
        clock_at_ndt = np.interp(ndt[:, 1], clock[:, 0], clock[:, 1]) if len(ndt) else []
        out['odom_state_age_ms'] = quantiles((clock_at_odom - odom[:, 0]) * 1e-6)
        out['ndt_observation_age_ms'] = quantiles((np.asarray(clock_at_ndt) - ndt[:, 0]) * 1e-6)
    output.mkdir(parents=True, exist_ok=True)
    (output / 'metrics.json').write_text(json.dumps(out, indent=2) + '\n')
    np.savez_compressed(output / 'ros_output_arrays.npz', odom=odom, ndt=ndt, clock=clock,
                        lateral_residual_mm=residual_body[:, 1] * 1000,
                        lateral_step_mm=position_step_body[:, 1] * 1000)
    t = (stamps - stamps[0]) * 1e-9
    fig, axes = plt.subplots(4, 1, figsize=(13, 11), sharex=True)
    axes[0].plot(t[1:][valid], residual_body[valid, 1] * 1000, linewidth=.5)
    axes[0].set_ylabel('lateral p−∫v (mm)')
    axes[1].plot(t, odom[:, 9], label='vx', linewidth=.5)
    axes[1].plot(t, odom[:, 10], label='vy', linewidth=.5)
    axes[1].legend()
    axes[1].set_ylabel('base velocity (m/s)')
    axes[2].plot(t[1:][valid], np.linalg.norm(dyaw[valid] - gyro_expected[valid], axis=1) * 1000,
                 linewidth=.5)
    axes[2].set_ylabel('rotation−∫ω (mrad)')
    if len(clock) > 1:
        axes[3].plot(t, (clock_at_odom - odom[:, 0]) * 1e-6, linewidth=.5)
    axes[3].set_ylabel('recorded state age (ms)')
    axes[3].set_xlabel('seconds after first Odometry Header')
    fig.tight_layout()
    fig.savefig(output / 'output_timeseries.png', dpi=160)
    plt.close(fig)
    if out['max_lateral_residual_header_ns'] is not None:
        center = out['max_lateral_residual_header_ns']
        select = np.abs(stamps - center) <= 500_000_000
        idx = np.flatnonzero(select)
        if idx.size >= 3:
            start, end = idx[0], idx[-1]
            local = (odom[start:end + 1, 2:4] - odom[start, 2:4]) * 100
            integrated = np.cumsum(np.vstack([np.zeros(2), expected[start:end, :2]]), axis=0) * 100
            fig, ax = plt.subplots(figsize=(8, 6))
            ax.plot(local[:, 0], local[:, 1], label='Odometry XY')
            ax.plot(integrated[:, 0], integrated[:, 1], label='integrated posterior v (approx)')
            ax.axis('equal')
            ax.set_xlabel('local east (cm)')
            ax.set_ylabel('local north (cm)')
            ax.legend()
            fig.tight_layout()
            fig.savefig(output / 'local_xy_cm.png', dpi=180)
            plt.close(fig)
    print(json.dumps(out, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('bag', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--start-header-ns', type=int)
    parser.add_argument('--end-header-ns', type=int)
    args = parser.parse_args()
    evaluate(*load_bag(args.bag, args.start_header_ns, args.end_header_ns), args.output)
