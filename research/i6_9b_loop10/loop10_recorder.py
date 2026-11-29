#!/usr/bin/env python3
"""Small, compressed runtime telemetry for Loop10 short closed-loop trials."""
import argparse
import csv
import gzip
import math
import os
import time
from pathlib import Path

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped
from geometry_msgs.msg import TwistWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from std_msgs.msg import Float32, String
from tf2_msgs.msg import TFMessage


def ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def yaw(q):
    # Full quaternion yaw formula; omitting q.z^2 biases heading for nonzero yaw.
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Recorder(Node):
    def __init__(self, out):
        super().__init__('loop10_i69b_recorder', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out = Path(out)
        self.out.mkdir(parents=True, exist_ok=True)
        self.files, self.counts = {}, {}
        self.best = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                               reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub(Odometry, '/localization/pose_twist_fusion_filter/kinematic_state', self.odom, self.best)
        i7_candidates = (
            'b_delay_0ms', 'b_delay_10ms',
            'c_tau20_delay_0ms', 'c_tau20_delay_10ms',
            'c_tau50_delay_0ms', 'c_tau50_delay_10ms',
            'c_tau100_delay_0ms', 'c_tau100_delay_10ms',
            'c_tau200_delay_0ms', 'c_tau200_delay_10ms',
            'd_joint_tau50_delay_0ms')
        selected_candidates = os.environ.get('I7_CANDIDATES')
        if selected_candidates:
            i7_candidates = tuple(x for x in selected_candidates.split(',') if x)
        for name in i7_candidates:
            self.sub(Odometry, '/localization/eskf/i7/' + name,
                     lambda m, n=name: self.candidate(n, m), self.best)
        self.sub(TwistWithCovarianceStamped, '/localization/wheel_velocity', self.wheel_twist, self.best)
        self.sub(PoseWithCovarianceStamped, '/localization/ndt_pose', self.pose, self.best)
        self.sub(TFMessage, '/tf', self.tf, self.best)
        self.sub(DiagnosticArray, '/diagnostics', self.diag, self.best)
        self.sub(DiagnosticArray, '/eskf_i6/diagnostics', self.diag, self.best)
        self.sub(String, '/eskf_i6/state', lambda m: self.row('state', [time.monotonic_ns(), m.data]), self.best)
        for suffix in ('ndt_score', 'ndt_iteration', 'ndt_matching_time', 'ndt_probability'):
            self.sub(Float32, '/localization/' + suffix,
                     lambda m, s=suffix: self.row('ndt_metrics', [time.monotonic_ns(), s, m.data]), self.best)
        for name in ('deskew/status', 'deskew/debug'):
            from std_msgs.msg import Float64MultiArray
            self.sub(Float64MultiArray, '/localization/' + name,
                     lambda m, n=name: self.row('deskew', [time.monotonic_ns(), n, list(m.data)]), qos_profile_sensor_data)
        from rosgraph_msgs.msg import Clock
        self.sub(Clock, '/clock', lambda m: self.row('clock', [ns(m.clock)]), qos_profile_sensor_data)
        self.create_timer(5.0, self.flush_counts)

    def sub(self, typ, topic, callback, qos):
        self.create_subscription(typ, topic, callback, qos)

    def row(self, name, values):
        self.counts[name] = self.counts.get(name, 0) + 1
        if name not in self.files:
            f = gzip.open(self.out / (name + '.csv.gz'), 'wt', newline='', compresslevel=1)
            w = csv.writer(f)
            w.writerow(['record'] + [f'v{i}' for i in range(len(values))])
            self.files[name] = (f, w)
        self.files[name][1].writerow([self.counts[name]] + [repr(v) if isinstance(v, (list, tuple)) else v for v in values])

    def pose(self, m):
        p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
        self.row('ndt', [ns(m.header.stamp), m.header.frame_id, p.x, p.y, p.z, yaw(q),
                         c[0], c[7], c[14], c[35], time.monotonic_ns()])

    def odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        v, w, c = m.twist.twist.linear, m.twist.twist.angular, m.pose.covariance
        self.row('odom', [ns(m.header.stamp), p.x, p.y, p.z, yaw(q), v.x, v.y, v.z,
                          w.x, w.y, w.z, c[0], c[7], c[14], c[35], time.monotonic_ns()])

    def candidate(self, name, m):
        p, q, c = m.pose.pose.position, m.pose.pose.orientation, m.pose.covariance
        v = m.twist.twist.linear
        self.row('i7_' + name, [ns(m.header.stamp), p.x, p.y, p.z, yaw(q),
                                v.x, v.y, v.z, c[0], c[7], c[14], c[35],
                                q.x, q.y, q.z, q.w,
                                time.monotonic_ns()])

    def wheel_twist(self, m):
        v=m.twist.twist.linear
        self.row('wheel_velocity', [ns(m.header.stamp), v.x, v.y, v.z,
                                    m.twist.covariance[0], time.monotonic_ns()])

    def tf(self, m):
        for t in m.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'base_link':
                p, q = t.transform.translation, t.transform.rotation
                self.row('map_base_tf', [ns(t.header.stamp), p.x, p.y, p.z, yaw(q), time.monotonic_ns()])

    def diag(self, m):
        recv = time.monotonic_ns()
        for s in m.status:
            self.row('diagnostics', [ns(m.header.stamp), s.name, s.level, s.message,
                                     repr([(x.key, x.value) for x in s.values]), recv])

    def flush_counts(self):
        (self.out / 'recorder_counts.txt').write_text('\n'.join(f'{k}={v}' for k, v in sorted(self.counts.items())))

    def close(self):
        self.flush_counts()
        for f, _ in self.files.values():
            f.close()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--out', required=True)
    args = p.parse_args()
    rclpy.init()
    node = Recorder(args.out)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
