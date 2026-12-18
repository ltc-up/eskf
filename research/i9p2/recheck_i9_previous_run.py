#!/usr/bin/env python3
"""Recheck the previous I9 Loop8 trajectory disagreement using indexed MCAP seek."""
import argparse
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ODOM = '/localization/pose_twist_fusion_filter/kinematic_state'

def reader(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in topics if t in types]))
    return r, types

def stamp(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--bag', default='/media/ltc/T7/loop8_loc')
    ap.add_argument('--output', default='/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9_startup_refactor_2026-12-04/replays/A_closed_1095_1155_i9/ros_outputs')
    ap.add_argument('--bag-start-ns', type=int, default=1791995938851263474)
    ap.add_argument('--from-sec', type=float, default=1088.0)
    ap.add_argument('--duration-sec', type=float, default=67.0)
    args = ap.parse_args()
    start = args.bag_start_ns + int(args.from_sec * 1e9)
    stop = start + int(args.duration_sec * 1e9)
    raw, raw_types = reader(args.bag, [ODOM])
    raw.seek(start)
    ref = []
    msg_type = get_message(raw_types[ODOM])
    while raw.has_next():
        topic, data, recv_ns = raw.read_next()
        if recv_ns > stop:
            break
        m = deserialize_message(data, msg_type)
        if start - int(2e8) <= stamp(m) <= stop + int(2e8):
            ref.append((stamp(m), [m.pose.pose.position.x, m.pose.pose.position.y]))
    out, out_types = reader(args.output, [ODOM])
    msg_type = get_message(out_types[ODOM])
    estimate = []
    while out.has_next():
        _, data, _ = out.read_next()
        m = deserialize_message(data, msg_type)
        estimate.append((stamp(m), [m.pose.pose.position.x, m.pose.pose.position.y]))
    rt = np.asarray([x[0] for x in ref], dtype=np.int64)
    rp = np.asarray([x[1] for x in ref])
    et = np.asarray([x[0] for x in estimate], dtype=np.int64)
    ep = np.asarray([x[1] for x in estimate])
    idx = np.clip(np.searchsorted(rt, et), 1, len(rt) - 1)
    left = np.abs(rt[idx - 1] - et) < np.abs(rt[idx] - et)
    j = np.where(left, idx - 1, idx)
    dt = np.abs(rt[j] - et) / 1e9
    err = np.linalg.norm(ep - rp[j], axis=1)
    print(f'reference_count={len(ref)} output_count={len(estimate)}')
    print('nearest_header_delta_ms P50/P95/max =', np.percentile(dt * 1000, [50, 95, 100]))
    print('XY_disagreement_m mean/P95/max =', np.mean(err), np.percentile(err, 95), np.max(err))
    for threshold in (10, 50, 100):
        i = np.flatnonzero(err > threshold)
        if len(i):
            print(f'first_over_{threshold}m_sec={(et[i[0]] - args.bag_start_ns) / 1e9:.6f}')
    i = int(np.argmax(err))
    print(f'max_disagreement_sec={(et[i] - args.bag_start_ns) / 1e9:.6f}')

if __name__ == '__main__':
    main()
