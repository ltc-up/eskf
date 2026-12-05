#!/usr/bin/env python3
"""Replay frozen Loop8 deskew scans and their recorded offline-only seed poses."""
import argparse
import json
import math
import struct
import time
from pathlib import Path

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from eskf_localizer.msg import LidarMatch
from rclpy.node import Node
from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def stamp(ns):
    from builtin_interfaces.msg import Time
    t = Time()
    t.sec, t.nanosec = divmod(int(ns), 1_000_000_000)
    return t


def quat_from_rot(R):
    # Stable branch-based matrix-to-quaternion, ROS order x,y,z,w.
    tr = float(np.trace(R))
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w = 0.25 * s; x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s; z = (R[1, 0] - R[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]) * 2
            w = (R[2, 1] - R[1, 2]) / s; x = 0.25*s
            y = (R[0, 1] + R[1, 0]) / s; z = (R[0, 2] + R[2, 0]) / s
        elif i == 1:
            s = math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]) * 2
            w = (R[0, 2] - R[2, 0]) / s; x = (R[0, 1] + R[1, 0]) / s
            y = 0.25*s; z = (R[1, 2] + R[2, 1]) / s
        else:
            s = math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]) * 2
            w = (R[1, 0] - R[0, 1]) / s; x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s; z = 0.25*s
    return x, y, z, w


class FrozenReplay(Node):
    def __init__(self, args):
        super().__init__('i10p2_frozen_scan_replay')
        replay_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=20, reliability=ReliabilityPolicy.RELIABLE)
        self.cloud_pub = self.create_publisher(PointCloud2, args.cloud_topic, replay_qos)
        self.seed_pub = self.create_publisher(Odometry, args.seed_topic, replay_qos)
        self.acks = set()
        self.match_sub = self.create_subscription(
            LidarMatch, '/localization/lidar_match',
            lambda msg: self.acks.add(int(msg.pose.header.stamp.sec) * 1_000_000_000 + int(msg.pose.header.stamp.nanosec)),
            replay_qos)
        self.args = args

    def wait_for_subscribers(self, timeout_s=30.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            cloud_count = self.cloud_pub.get_subscription_count()
            seed_count = self.seed_pub.get_subscription_count()
            match_publishers = self.match_sub.get_publisher_count()
            if cloud_count >= 1 and seed_count >= 1 and match_publishers >= 1:
                self.get_logger().info(
                    f"ROS graph ready: cloud_subscribers={cloud_count}, seed_subscribers={seed_count}, "
                    f"match_publishers={match_publishers}")
                return
        raise RuntimeError(
            f"frontend graph timeout: cloud={self.cloud_pub.get_subscription_count()}, "
            f"seed={self.seed_pub.get_subscription_count()}, matches={self.match_sub.get_publisher_count()}")

    def run(self):
        self.wait_for_subscribers()
        entries = json.loads(self.args.manifest.read_text())['cases']
        if self.args.limit:
            entries = entries[:self.args.limit]
        period = 1.0 / self.args.rate
        fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                  for n, o in [('x',0),('y',4),('z',8),('intensity',12)]]
        started = time.monotonic()
        for i, entry in enumerate(entries):
            path = Path(self.args.scan_dir) / f"{entry['stamp_ns']}.bin"
            raw = path.read_bytes()
            count = struct.unpack_from('<Q', raw)[0]
            if count != entry['points'] or len(raw) != 8 + count * 16:
                raise RuntimeError(f"bad frozen scan contract at {path}: count={count}, bytes={len(raw)}")
            T = np.asarray(entry['seed'], dtype=np.float64)
            if T.shape != (4,4) or not np.isfinite(T).all():
                raise RuntimeError(f"invalid seed at {entry['stamp_ns']}")
            q = quat_from_rot(T[:3,:3])
            odom = Odometry()
            odom.header.stamp = stamp(entry['seed_stamp_ns'])
            odom.header.frame_id = 'map'; odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = map(float, T[:3,3])
            (odom.pose.pose.orientation.x, odom.pose.pose.orientation.y,
             odom.pose.pose.orientation.z, odom.pose.pose.orientation.w) = q
            cloud = PointCloud2()
            cloud.header = Header(stamp=stamp(entry['stamp_ns']), frame_id='base_link')
            cloud.height = 1; cloud.width = count; cloud.fields = fields
            cloud.is_bigendian = False; cloud.point_step = 16; cloud.row_step = 16 * count
            cloud.is_dense = True; cloud.data = raw[8:]
            # The component selects its nearest seed by sensor Header time.
            self.seed_pub.publish(odom)
            time.sleep(0.002)
            self.cloud_pub.publish(cloud)
            # Use the component's atomic Header as an acknowledgement so the
            # fixed-input benchmark never confuses a published scan with a
            # processed one. Retry only when no output arrives.
            deadline = time.monotonic() + 3.0
            retries = 0
            while int(entry['stamp_ns']) not in self.acks and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.01)
            while int(entry['stamp_ns']) not in self.acks and retries < 2:
                retries += 1
                self.get_logger().warning(f"no match ack for {entry['stamp_ns']}; retry {retries}")
                self.seed_pub.publish(odom); time.sleep(0.002); self.cloud_pub.publish(cloud)
                deadline = time.monotonic() + 3.0
                while int(entry['stamp_ns']) not in self.acks and time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.01)
            if int(entry['stamp_ns']) not in self.acks:
                raise RuntimeError(f"no frontend acknowledgement after retries: {entry['stamp_ns']}")
            self.acks.discard(int(entry['stamp_ns']))
            due = started + (i + 1) * period
            delay = due - time.monotonic()
            if delay > 0:
                time.sleep(delay)
            if i % 100 == 0:
                self.get_logger().info(f"published {i+1}/{len(entries)} scans, offset={entry['offset']:.3f}s")
        self.get_logger().info(f"published {len(entries)} scans in {time.monotonic()-started:.2f}s")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--manifest', type=Path, required=True)
    ap.add_argument('--scan-dir', type=Path, required=True)
    ap.add_argument('--rate', type=float, default=20.0)
    ap.add_argument('--limit', type=int, default=0)
    ap.add_argument('--cloud-topic', default='/sensor/lidar_fusion/points')
    ap.add_argument('--seed-topic', default='/localization/eskf/seed_odom')
    args = ap.parse_args()
    rclpy.init()
    node = FrozenReplay(args)
    try:
        node.run()
    finally:
        node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__':
    main()
