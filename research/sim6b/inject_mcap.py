#!/usr/bin/env python3
"""Create deterministic SIM-6B MCAPs with controlled LiDAR/Kistler anomalies.

Differences from research/sim6a/inject_mcap.py:
  * `single` injects exactly one frame; `step` (alias: `bias`) injects every
    frame in the window. SIM-6A's `jump` actually injected a 1 s window, so
    `jump` is accepted as an alias of `step` for reproducing old bags only.
  * Position and attitude offsets can be expressed in the vehicle body frame.
    The body->map rotation for injection is taken from GT orientation at the
    same Header time (offline construction only; never used by the filter).
  * `drift` ramps linearly in the window; `--drift-seconds` sets the ramp.
  * Kistler faults: invalid status, dropped measurement, wrong velocity.
"""
import argparse
from pathlib import Path

import numpy as np
import yaml
import rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

LIDAR = '/localization/lidar_match'
KISTLER = '/sensor/kistler/measurement'
KISTLER_STATUS = '/sensor/kistler/status'


def stamp_of(msg):
    h = msg.pose.header if hasattr(msg, 'pose') else msg.header
    return h.stamp.sec + h.stamp.nanosec * 1e-9


def load_gt_rot():
    import sys
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import sim6b_common as C
    gt = C.load_gt()
    return Slerp(gt['t'], gt['q'])


def body_delta_rotation(dyaw, droll, dpitch):
    return Rotation.from_euler('zxy', [dyaw, droll, dpitch])


def apply_lidar(msg, args, scale, gt_rot):
    pose = msg.pose.pose.pose
    t = stamp_of(msg)
    dyaw = args.dyaw_deg * scale * np.pi / 180.
    droll = args.roll_deg * scale * np.pi / 180.
    dpitch = args.pitch_deg * scale * np.pi / 180.
    dbody = body_delta_rotation(dyaw, droll, dpitch)
    q_old = Rotation.from_quat([pose.orientation.x, pose.orientation.y,
                                pose.orientation.z, pose.orientation.w])
    if args.frame == 'body':
        # R_gt maps body -> map (estimate frame after load_gt coordinate contract)
        r_gt = Rotation.from_quat(gt_rot(t).as_quat())
        dp_map = r_gt.apply([args.dx * scale, args.dy * scale, args.dz * scale])
        q_new = q_old * dbody
    else:
        dp_map = np.array([args.dx * scale, args.dy * scale, args.dz * scale])
        q_new = dbody * q_old
    pose.position.x += float(dp_map[0])
    pose.position.y += float(dp_map[1])
    pose.position.z += float(dp_map[2])
    quat = q_new.as_quat()
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, quat)


def apply_kistler(msg, args):
    if args.kistler_mode == 'wrong':
        msg.velocity_raw.x += args.kistler_dvx
        msg.velocity_raw.y += args.kistler_dvy
        msg.velocity.x += args.kistler_dvx
        msg.velocity.y += args.kistler_dvy
        msg.resultant_velocity_raw.x = float(np.hypot(msg.velocity_raw.x, msg.velocity_raw.y))
        msg.resultant_velocity.x = float(np.hypot(msg.velocity.x, msg.velocity.y))
        msg.angle_raw = float(np.arctan2(msg.velocity_raw.y, msg.velocity_raw.x))
        msg.angle = float(np.arctan2(msg.velocity.y, msg.velocity.x))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--source', type=Path, required=True)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--mode', required=True,
                    choices=['none', 'single', 'step', 'jump', 'bias', 'drift',
                             'yaw', 'rollpitch', 'drop',
                             'kistler_invalid', 'kistler_drop', 'kistler_wrong'])
    ap.add_argument('--start-s', type=float, default=0.)
    ap.add_argument('--end-s', type=float, default=0.)
    ap.add_argument('--dx', type=float, default=0.)
    ap.add_argument('--dy', type=float, default=0.)
    ap.add_argument('--dz', type=float, default=0.)
    ap.add_argument('--dyaw-deg', type=float, default=0.)
    ap.add_argument('--roll-deg', type=float, default=0.)
    ap.add_argument('--pitch-deg', type=float, default=0.)
    ap.add_argument('--drift-seconds', type=float, default=0.)
    ap.add_argument('--duration-s', type=float, default=0., help='alias of --drift-seconds')
    ap.add_argument('--frame', choices=['body', 'world'], default='body')
    ap.add_argument('--kistler-dvx', type=float, default=0.)
    ap.add_argument('--kistler-dvy', type=float, default=0.)
    args = ap.parse_args()
    if args.out.exists():
        raise SystemExit(f'refuse overwrite: {args.out}')
    drift_s = args.drift_seconds or args.duration_s
    mode = args.mode
    if mode == 'jump':
        mode = 'step'
    if mode == 'bias':
        mode = 'step'
    if mode in ('kistler_invalid',):
        args.kistler_mode = 'invalid'
    elif mode == 'kistler_drop':
        args.kistler_mode = 'drop'
    elif mode == 'kistler_wrong':
        args.kistler_mode = 'wrong'
    else:
        args.kistler_mode = None
    gt_rot = load_gt_rot() if mode in ('single', 'step', 'drift', 'yaw', 'rollpitch') else None

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(args.source), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(args.out), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    for t in reader.get_all_topics_and_types():
        writer.create_topic(t)
    counts = {'total': 0, 'lidar': 0, 'lidar_changed': 0, 'lidar_dropped': 0,
              'kistler': 0, 'kistler_changed': 0, 'kistler_dropped': 0,
              'kistler_status_changed': 0}
    first_lidar = None
    spoke_single = False
    while reader.has_next():
        topic, raw, ts = reader.read_next()
        counts['total'] += 1
        msg = None
        if topic == LIDAR:
            msg = deserialize_message(raw, get_message(types[topic]))
            if first_lidar is None:
                first_lidar = stamp_of(msg)
            rel = stamp_of(msg) - first_lidar
            active = rel >= args.start_s and (args.end_s <= args.start_s or rel < args.end_s)
            counts['lidar'] += 1
            if mode == 'drop' and active:
                counts['lidar_dropped'] += 1
                continue
            if mode in ('single', 'step', 'drift', 'yaw', 'rollpitch') and active:
                take = (mode != 'single' or not spoke_single)
                if take:
                    if mode == 'drift':
                        scale = min(1., max(0., (rel - args.start_s) /
                                            max(drift_s, 1e-9)))
                    else:
                        scale = 1.
                    apply_lidar(msg, args, scale, gt_rot)
                    counts['lidar_changed'] += 1
                    raw = serialize_message(msg)
                    spoke_single = True
        elif topic == KISTLER:
            if args.kistler_mode == 'drop':
                msg = deserialize_message(raw, get_message(types[topic]))
                rel = stamp_of(msg) - first_lidar if first_lidar is not None else 0.
                if rel >= args.start_s and (args.end_s <= args.start_s or rel < args.end_s):
                    counts['kistler_dropped'] += 1
                    continue
            elif args.kistler_mode == 'wrong':
                msg = deserialize_message(raw, get_message(types[topic]))
                rel = stamp_of(msg) - first_lidar if first_lidar is not None else 0.
                if rel >= args.start_s and (args.end_s <= args.start_s or rel < args.end_s):
                    apply_kistler(msg, args)
                    counts['kistler_changed'] += 1
                    raw = serialize_message(msg)
            counts['kistler'] += 1
        elif topic == KISTLER_STATUS and args.kistler_mode == 'invalid':
            msg = deserialize_message(raw, get_message(types[topic]))
            rel = stamp_of(msg) - first_lidar if first_lidar is not None else 0.
            if rel >= args.start_s and (args.end_s <= args.start_s or rel < args.end_s):
                msg.stst = 1
                counts['kistler_status_changed'] += 1
                raw = serialize_message(msg)
        writer.write(topic, raw, ts)

    manifest = {
        'source': str(args.source), 'mode': args.mode, 'resolved_mode': mode,
        'frame': args.frame,
        'start_s': args.start_s, 'end_s': args.end_s, 'drift_seconds': drift_s,
        'dx': args.dx, 'dy': args.dy, 'dz': args.dz,
        'dyaw_deg': args.dyaw_deg, 'roll_deg': args.roll_deg,
        'pitch_deg': args.pitch_deg,
        'kistler_dvx': args.kistler_dvx, 'kistler_dvy': args.kistler_dvy,
        'time_base': 'Header stamps; window start relative to first LiDAR Header',
        'counts': counts,
    }
    (args.out / 'sim6b_manifest.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False))
    print(counts)


if __name__ == '__main__':
    main()
