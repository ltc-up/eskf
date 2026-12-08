#!/usr/bin/env python3
"""Verify the SIM-0 GT/map contract against independent recorded TF samples."""

import argparse
import json

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp


def quaternion(message):
    return [message.x, message.y, message.z, message.w]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag")
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=args.bag, storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(
        topics=["/flyeagle/ground_truth", "/tf", "/tf_static"]))
    gt_times, gt_positions, gt_quaternions = [], [], []
    tf_times, tf_positions, tf_quaternions = [], [], []
    base_to_origin = None
    while reader.has_next():
        topic, payload, _ = reader.read_next()
        message_type = "geometry_msgs/msg/PoseStamped" if topic == "/flyeagle/ground_truth" else "tf2_msgs/msg/TFMessage"
        message = deserialize_message(payload, get_message(message_type))
        if topic == "/flyeagle/ground_truth":
            gt_times.append(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9)
            p = message.pose.position
            gt_positions.append([p.x, p.y, p.z])
            gt_quaternions.append(quaternion(message.pose.orientation))
        elif topic == "/tf_static":
            for transform in message.transforms:
                if transform.header.frame_id == "base_link" and transform.child_frame_id == "local_origin":
                    v = transform.transform.translation
                    base_to_origin = np.array([v.x, v.y, v.z])
        else:
            for transform in message.transforms:
                if transform.header.frame_id != "map" or transform.child_frame_id != "base_link":
                    continue
                tf_times.append(transform.header.stamp.sec + transform.header.stamp.nanosec * 1e-9)
                p = transform.transform.translation
                tf_positions.append([p.x, p.y, p.z])
                tf_quaternions.append(quaternion(transform.transform.rotation))
    if base_to_origin is None:
        raise RuntimeError("recorded base_link to local_origin transform missing")
    gt_times = np.asarray(gt_times)
    tf_times = np.asarray(tf_times)
    inside = (tf_times >= gt_times[0]) & (tf_times <= gt_times[-1])
    times = tf_times[inside]
    positions = np.column_stack([np.interp(times, gt_times, np.asarray(gt_positions)[:, axis])
                                 for axis in range(3)])
    gt_rotations = Slerp(gt_times, Rotation.from_quat(gt_quaternions))(times)
    # Compare full SO(3) contracts. The position triple follows NED ordering,
    # but the PoseStamped has no frame_id; its quaternion convention must be
    # tested separately against the recorded TF, without fitting any transform.
    ned_to_enu = Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
    frd_to_flu = Rotation.from_matrix([[1, 0, 0], [0, -1, 0], [0, 0, -1]])
    models = {
        "ned_world_only": ned_to_enu * gt_rotations,
        "ned_frd_to_enu_flu": ned_to_enu * gt_rotations * frd_to_flu,
        "ned_frd_inverse_to_enu_flu": ned_to_enu * gt_rotations.inv() * frd_to_flu,
        "fixed_world_quaternion_left": ned_to_enu * frd_to_flu * gt_rotations,
    }
    predicted_rotations = models["fixed_world_quaternion_left"]
    local_origin = positions[:, [1, 0, 2]].copy()
    local_origin[:, 2] *= -1
    predicted_base = local_origin - predicted_rotations.apply(base_to_origin)
    observed_rotations = Rotation.from_quat(np.asarray(tf_quaternions)[inside])
    position_error = np.linalg.norm(predicted_base - np.asarray(tf_positions)[inside], axis=1)
    attitude_error = (observed_rotations * predicted_rotations.inv()).magnitude() * 180 / np.pi
    nearest = np.searchsorted(gt_times, times)
    nearest = np.clip(nearest, 1, len(gt_times) - 1)
    nearest -= (abs(times - gt_times[nearest - 1]) < abs(times - gt_times[nearest]))
    sample_positions = np.asarray(gt_positions)[nearest]
    sample_rotations = Rotation.from_euler("z", 90, degrees=True) * Rotation.from_quat(
        np.asarray(gt_quaternions)[nearest])
    sample_origin = sample_positions[:, [1, 0, 2]].copy()
    sample_origin[:, 2] *= -1
    sample_base = sample_origin - sample_rotations.apply(base_to_origin)
    sample_error = np.linalg.norm(sample_base - np.asarray(tf_positions)[inside], axis=1)
    nearby_errors = []
    for shift in (-2, -1, 0, 1, 2):
        indices = np.clip(nearest + shift, 0, len(gt_times) - 1)
        source = np.asarray(gt_positions)[indices]
        attitude = Rotation.from_euler("z", 90, degrees=True) * Rotation.from_quat(
            np.asarray(gt_quaternions)[indices])
        origin = source[:, [1, 0, 2]].copy()
        origin[:, 2] *= -1
        nearby_errors.append(np.linalg.norm(origin - attitude.apply(base_to_origin)
                                            - np.asarray(tf_positions)[inside], axis=1))
    nearby_error = np.min(np.stack(nearby_errors), axis=0)
    # Vehicle-forward kinematic cross-check at moving GT samples. This does
    # not fit a transform; it tests whether each fixed convention points along
    # the measured displacement in the recorded NED position components.
    gt_xyz = np.asarray(gt_positions)
    dt = gt_times[2:] - gt_times[:-2]
    velocity_ned = (gt_xyz[2:] - gt_xyz[:-2]) / dt[:, None]
    speed = np.linalg.norm(velocity_ned, axis=1)
    moving = (speed > 5.0) & (dt > 0) & (dt < 0.04)
    source_rotations = Rotation.from_quat(gt_quaternions)[1:-1]
    forward = source_rotations.apply(np.array([1.0, 0.0, 0.0]))
    forward_models = {
        "raw_quaternion_forward_in_NED": forward,
        "fixed_FrdFlu_left_forward_in_NED": frd_to_flu.apply(forward),
    }
    motion_alignment = {}
    for name, direction in forward_models.items():
        cosine = np.clip(np.sum(direction[moving] * velocity_ned[moving], axis=1) / speed[moving], -1, 1)
        motion_alignment[name] = np.percentile(np.degrees(np.arccos(cosine)), [50,95,99,100]).tolist()
    model_errors = {}
    for name, model in models.items():
        error = (observed_rotations * model.inv()).magnitude() * 180 / np.pi
        model_errors[name] = np.percentile(error, [50, 95, 99, 100]).tolist()
    results = {
        "gt_frame_id": "empty",
        "quaternion_model_SO3_error_deg_p50_p95_p99_max": model_errors,
        "gt_forward_vs_motion_deg_p50_p95_p99_max": motion_alignment,
        "gt_forward_motion_samples": int(moving.sum()),
        "position_components": "map local_origin = [GT.y, GT.x, -GT.z] (NED components to ENU)",
        "attitude_contract": "R_map_base = R_ENU_NED * R_FLU_FRD * R_GT (fixed rotations, verified against recorded TF; source quaternion semantics pending publisher audit)",
        "base_link_to_local_origin_m": base_to_origin.tolist(),
        "pairs": int(len(times)),
        "position_error_m_p50_p95_p99_max": np.percentile(position_error, [50, 95, 99, 100]).tolist(),
        "nearest_sample_position_error_m_p50_p95_p99_max": np.percentile(sample_error, [50, 95, 99, 100]).tolist(),
        "nearest_sample_exact_below_1mm_fraction": float((sample_error < 0.001).mean()),
        "best_of_adjacent_5_samples_position_error_m_p50_p95_p99_max": np.percentile(
            nearby_error, [50, 95, 99, 100]).tolist(),
        "nearest_sample_timestamp_gap_ms_p50_p99_max": np.percentile(
            abs(times - gt_times[nearest]) * 1000, [50, 99, 100]).tolist(),
        "attitude_error_deg_p50_p95_p99_max": np.percentile(attitude_error, [50, 95, 99, 100]).tolist(),
        "position_error_m_over_0p1_count": int((position_error > 0.1).sum()),
    }
    with open(args.output, "w", encoding="utf-8") as stream:
        json.dump(results, stream, indent=2)
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
