#!/usr/bin/env python3
"""Create a deterministic SIM-6A MCAP with controlled LiDAR anomalies."""
import argparse
from pathlib import Path
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from eskf_localizer.msg import LidarMatch
from scipy.spatial.transform import Rotation

LIDAR = '/localization/lidar_match'

def stamp(msg):
    h = msg.pose.header
    return h.stamp.sec + h.stamp.nanosec * 1e-9

def transform(msg, dx, dy, dz, dyaw):
    msg.pose.pose.pose.position.x += dx
    msg.pose.pose.pose.position.y += dy
    msg.pose.pose.pose.position.z += dz
    q = msg.pose.pose.pose.orientation
    r = Rotation.from_quat([q.x, q.y, q.z, q.w])
    nq = Rotation.from_euler('z', dyaw) * r
    q.x, q.y, q.z, q.w = map(float, nq.as_quat())

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--mode', choices=['none', 'jump', 'bias', 'drift', 'yaw', 'rollpitch', 'drop'], default='none')
    ap.add_argument('--start-s', type=float, default=0.)
    ap.add_argument('--end-s', type=float, default=0.)
    ap.add_argument('--dx', type=float, default=0.)
    ap.add_argument('--dy', type=float, default=0.)
    ap.add_argument('--dz', type=float, default=0.)
    ap.add_argument('--dyaw-deg', type=float, default=0.)
    ap.add_argument('--roll-deg', type=float, default=0.)
    ap.add_argument('--pitch-deg', type=float, default=0.)
    ap.add_argument('--duration-s', type=float, default=0.)
    args = ap.parse_args()
    if args.out.exists():
        raise SystemExit(f'refuse overwrite: {args.out}')
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.source), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    topics = reader.get_all_topics_and_types()
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.out), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    for t in topics:
        writer.create_topic(t)
    first = None
    first_lidar_header = None
    counts = {'total': 0, 'lidar': 0, 'changed': 0, 'dropped': 0}
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        counts['total'] += 1
        if first is None: first = ts
        if topic != LIDAR:
            writer.write(topic, raw, ts)
            continue
        counts['lidar'] += 1
        msg = deserialize_message(raw, LidarMatch)
        if first_lidar_header is None:
            first_lidar_header = stamp(msg)
        rel = stamp(msg) - first_lidar_header
        active = rel >= args.start_s and (args.end_s <= args.start_s or rel < args.end_s)
        if args.mode == 'drop' and active:
            counts['dropped'] += 1
            continue
        if active and args.mode != 'none':
            if args.mode == 'drift':
                scale = max(0., rel - args.start_s) / max(args.duration_s, 1e-9)
                dx, dy, dz, dyaw = args.dx * scale, args.dy * scale, args.dz * scale, args.dyaw_deg * scale
            elif args.mode == 'yaw':
                dx, dy, dz, dyaw = 0., 0., 0., args.dyaw_deg
            elif args.mode == 'rollpitch':
                dx, dy, dz, dyaw = 0., 0., 0., 0.
            else:
                dx, dy, dz, dyaw = args.dx, args.dy, args.dz, args.dyaw_deg
            if args.mode == 'rollpitch':
                q = msg.pose.pose.pose.orientation
                r = Rotation.from_quat([q.x, q.y, q.z, q.w])
                nq = Rotation.from_euler('xyz', [args.roll_deg, args.pitch_deg, 0.], degrees=True) * r
                q.x, q.y, q.z, q.w = map(float, nq.as_quat())
            else:
                transform(msg, dx, dy, dz, dyaw * 3.141592653589793 / 180.)
            counts['changed'] += 1
            raw = serialize_message(msg)
        writer.write(topic, raw, ts)
    (args.out / 'sim6a_manifest.yaml').write_text(yaml.safe_dump({
        'source': str(args.source), 'mode': args.mode, 'start_s': args.start_s, 'end_s': args.end_s,
        'dx': args.dx, 'dy': args.dy, 'dz': args.dz, 'dyaw_deg': args.dyaw_deg,
        'roll_deg': args.roll_deg, 'pitch_deg': args.pitch_deg, 'duration_s': args.duration_s,
        'counts': counts}, sort_keys=False))
    print(counts)

if __name__ == '__main__':
    main()
