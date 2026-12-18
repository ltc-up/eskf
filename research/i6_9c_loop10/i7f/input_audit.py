#!/usr/bin/env python3
"""Seek two short Loop10 windows; retain only derived Kistler/IMU statistics."""
import argparse
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

START_NS = 1792252424310191843
BAG = Path("/media/ltc/T7/loop10_loc")
TOPICS = {"/sensor/kistler/twist": "geometry_msgs/msg/TwistWithCovarianceStamped",
          "/sensor/bosch/imu": "sensor_msgs/msg/Imu"}


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def pct(x):
    x = np.asarray(x)
    return {"count": len(x), "p50": float(np.percentile(x, 50)),
            "p95": float(np.percentile(x, 95)), "p99": float(np.percentile(x, 99)),
            "max": float(np.max(x))}


def read_window(begin, end):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"),
                rosbag2_py.ConverterOptions(input_serialization_format="cdr",
                                            output_serialization_format="cdr"))
    classes = {name: get_message(kind) for name, kind in TOPICS.items()}
    reader.seek(START_NS + int(begin * 1e9))
    samples = {name: [] for name in TOPICS}
    while reader.has_next():
        name, data, received = reader.read_next()
        if received >= START_NS + int(end * 1e9):
            break
        if name not in classes:
            continue
        msg = deserialize_message(data, classes[name])
        if name.endswith("imu"):
            samples[name].append((stamp(msg), msg.angular_velocity.z,
                                  msg.linear_acceleration.x, msg.linear_acceleration.y))
        else:
            samples[name].append((stamp(msg), msg.twist.twist.linear.x,
                                  msg.twist.twist.linear.y))
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    out = {}
    for begin, end in ((920, 945), (1120, 1145)):
        data = read_window(begin, end)
        twist = np.asarray(data["/sensor/kistler/twist"])
        imu = np.asarray(data["/sensor/bosch/imu"])
        moving = np.isfinite(twist).all(axis=1) & (twist[:, 1] > 5.)
        x = twist[moving]
        dt = np.diff(imu[:, 0])
        # A causal five-point box FIR is an illustrative sensitivity, not a
        # noise-calibrated production choice. Residuals include real dynamics.
        omega = imu[:, 1]
        raw_hf = np.diff(omega)
        fir = np.convolve(omega, np.ones(5) / 5., mode="valid")
        fir_hf = np.diff(fir)
        out[f"{begin}_{end}"] = {
            "kistler_twist_frame": "kistler",
            "kistler_vx_mps": pct(x[:, 1]),
            "kistler_abs_vy_mps": pct(np.abs(x[:, 2])),
            "kistler_abs_vy_over_vx": pct(np.abs(x[:, 2] / x[:, 1])),
            "bosch_header_interval_s": pct(dt[(dt > 0) & (dt < .1)]),
            "bosch_yaw_rate_radps": pct(np.abs(omega)),
            "bosch_yaw_rate_first_difference_std_raw": float(np.std(raw_hf)),
            "bosch_yaw_rate_first_difference_std_fir5": float(np.std(fir_hf)),
            "illustrative_fir5_group_delay_samples": 2,
            "note": "Kistler twist is a sensor-frame proxy; covariance/status and base lever compensation are not reconstructed here. FIR difference includes real motion."
        }
    with args.out.open("x") as output:
        output.write(json.dumps(out, indent=2) + "\n")
    print(json.dumps(out, indent=2))


if __name__ == "__main__":
    main()
