#!/usr/bin/env python3
"""Read only VectorNav reference quality from an indexed MCAP, never play ROS."""
import argparse
import csv
import json
import time
from collections import Counter
from pathlib import Path
import rosbag2_py
from rclpy.serialization import deserialize_message
from vectornav_msgs.msg import GpsGroup, InsGroup

SEED = 1792252428095245774
WINDOWS = [(836., 870.), (888., 910.), (921.214946, 941.214946),
           (974., 1000.), (1025., 1075.), (1121.214946, 1141.214946)]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[
        '/vectornav/raw/gps', '/vectornav/raw/gps2', '/vectornav/raw/ins']))
    reader.seek(SEED+int(830e9))
    counts = Counter()
    start = time.monotonic()
    wall_timeout = False
    with (args.out/'reference_quality.csv').open('w') as stream:
        writer = csv.writer(stream)
        writer.writerow(['topic', 'header_ns', 'record_ns', 'relative_s', 'group_fields',
                         'fix_or_insmode', 'numsats', 'lat', 'lon', 'alt',
                         'posu_n_or_scalar', 'posu_e', 'posu_d'])
        while reader.has_next():
            if time.monotonic()-start > 60:
                wall_timeout = True; break
            topic, payload, record = reader.read_next()
            if record > SEED+int(1145e9): break
            cls = InsGroup if topic.endswith('/ins') else GpsGroup
            msg = deserialize_message(payload, cls)
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            t = (stamp-SEED)*1e-9
            if not any(a <= t < b for a, b in WINDOWS): continue
            if cls == GpsGroup:
                counts[(topic, msg.fix)] += 1
                quality = [msg.fix, msg.numsats]
                uncertainty = [msg.posu.x, msg.posu.y, msg.posu.z]
            else:
                counts[(topic, msg.insstatus.mode)] += 1
                quality = [msg.insstatus.mode, '']
                uncertainty = [msg.posu, '', '']
            writer.writerow([topic, stamp, record, t, msg.group_fields, *quality,
                             msg.poslla.x, msg.poslla.y, msg.poslla.z, *uncertainty])
    summary = {'counts': {str(k): v for k, v in counts.items()},
               'wall_s': time.monotonic()-start, 'wall_timeout': wall_timeout}
    (args.out/'reference_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))


if __name__ == '__main__':
    main()
