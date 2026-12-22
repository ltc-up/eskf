"""Stream unmodified Loop44 CDR and causal context to radar_fits. No filter priors."""
import argparse
import sqlite3
import struct
import sys
from collections import deque
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

parser = argparse.ArgumentParser()
parser.add_argument("bag", type=Path)
parser.add_argument("start", type=float)
parser.add_argument("stop", type=float)
args = parser.parse_args()
db = sqlite3.connect(args.bag.resolve().as_uri() + "?mode=ro", uri=True)
start = db.execute("select min(timestamp) from messages").fetchone()[0]
topics = {n: (i, typ) for i, n, typ in db.execute("select id,name,type from topics")}
radars = [f"/sensor/radar_{key}/points" for key in ("front", "back", "left", "right")]
wheel = "/flyeagle/a2rl/eav25_bsu/wheels_speed_01"
imu = "/sensor/bosch/imu"
stream = sys.stdout.buffer


def records(names, lo, hi):
    keys = {topics[n][0]: n for n in names}
    marks = ",".join("?" for n in names)
    rows = db.execute(f"select topic_id,timestamp,data from messages where topic_id in ({marks}) "
                      "and timestamp>=? and timestamp<? order by timestamp,id",
                      (*keys, start+int(lo*1e9), start+int(hi*1e9)))
    for i, rec, raw in rows:
        yield keys[i], rec, raw


def send(index, rec, raw, context):
    stream.write(struct.pack("<iqI5d", index, rec, len(raw), *context))
    stream.write(raw)


parents = {}
for name, rec, raw in records(["/tf_static"], 0, 5):
    send(-1, rec, raw, [0]*5)
    for edge in deserialize_message(raw, get_message(topics[name][1])).transforms:
        q = edge.transform.rotation
        parents[edge.child_frame_id] = edge.header.frame_id, Rotation.from_quat(
            [q.x, q.y, q.z, q.w]).as_matrix()

frame, rot = "imu_bosch", np.eye(3)
while frame != "base_link":
    frame, matrix = parents[frame]
    rot = matrix @ rot

recent = {wheel: deque(maxlen=500), imu: deque(maxlen=500)}
types = {n: get_message(topics[n][1]) for n in radars+[wheel, imu]}
for name, rec, raw in records(radars+[wheel, imu], args.start-1, args.stop):
    m = deserialize_message(raw, types[name])
    if name == wheel:
        rates = [getattr(m, f"wss_speed_{k}_rad_s") for k in ("fl", "fr", "rl", "rr")]
        recent[name].append((m.timestamp.nanoseconds, rec, [np.median(rates), max(map(abs, rates))]))
        continue
    t = m.header.stamp.sec*10**9 + m.header.stamp.nanosec
    if name == imu:
        w = m.angular_velocity
        recent[name].append((t, rec, list(rot @ [w.x, w.y, w.z])))
        continue
    if rec < start+int(args.start*1e9):
        continue
    context = []
    for source, age, size in [(wheel, 80000000, 2), (imu, 30000000, 3)]:
        candidates = [(h, v) for h, arrival, v in recent[source] if 0 <= t-h <= age and arrival <= t]
        context.extend(max(candidates, default=(0, [np.nan]*size))[1])
    send(radars.index(name), rec, raw, context)
