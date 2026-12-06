#!/usr/bin/env python3
"""Extract recorded ESKF outputs into CSV for I10-P3 consistency analysis."""
import argparse
import csv
import json
from pathlib import Path

from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


TOPICS = {
    '/localization/pose_twist_fusion_filter/kinematic_state': 'odom.csv',
    '/localization/eskf/seed_odom': 'seed.csv',
    '/localization/eskf/lidar_observation': 'lidar_observation.csv',
    '/diagnostics': 'diagnostics.csv',
    '/clock': 'clock.csv',
}


def odom_row(msg):
    p, q, v, w = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist.linear, msg.twist.twist.angular
    return [msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec, msg.header.frame_id,
            p.x, p.y, p.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, w.x, w.y, w.z]


def diag_rows(msg):
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    for s in msg.status:
        yield [stamp, msg.header.frame_id, s.name, s.level, s.message, s.hardware_id,
               json.dumps({kv.key: kv.value for kv in s.values}, sort_keys=True)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag', type=Path)
    ap.add_argument('out', type=Path)
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(a.bag), storage_id='mcap'),
                ConverterOptions(input_serialization_format='cdr',
                                 output_serialization_format='cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    files, writers = {}, {}
    try:
        for topic, name in TOPICS.items():
            if topic not in types:
                continue
            f = (a.out / name).open('w', newline='')
            w = csv.writer(f)
            w.writerow({'odom.csv': ['header_ns', 'frame_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                                     'vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
                        'seed.csv': ['header_ns', 'frame_id', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw',
                                     'vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
                        'lidar_observation.csv': ['header_ns', 'frame_id', 'name', 'level', 'message',
                                                  'hardware_id', 'values_json'],
                        'diagnostics.csv': ['header_ns', 'frame_id', 'name', 'level', 'message',
                                            'hardware_id', 'values_json'],
                        'clock.csv': ['header_ns']}[name])
            files[name] = f
            writers[name] = w
        cls = {topic: get_message(t) for topic, t in types.items() if topic in TOPICS}
        while reader.has_next():
            topic, data, _ = reader.read_next()
            if topic not in TOPICS:
                continue
            msg = deserialize_message(data, cls[topic])
            name = TOPICS[topic]
            if name in ('odom.csv', 'seed.csv'):
                writers[name].writerow(odom_row(msg))
            elif name == 'clock.csv':
                writers[name].writerow([msg.clock.sec * 10**9 + msg.clock.nanosec])
            else:
                for row in diag_rows(msg):
                    writers[name].writerow(row)
    finally:
        for f in files.values():
            f.close()


if __name__ == '__main__':
    main()
