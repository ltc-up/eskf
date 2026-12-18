#!/usr/bin/env python3
"""Re-score SIM-2 A/B/C/D on a common GT Header grid; no trajectory fitting."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

GT_BAG = Path("/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag")
RUNS = {
    "A": Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/ekf_ndt_omp_full2/output"),
    "B": Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output"),
    "C": Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-2/cuda_ndt_eskf_full4/output"),
    "D": Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-2/far_lio_full1/output"),
}
TOPICS = {
    "A": "/localization/pose_twist_fusion_filter/kinematic_state",
    "B": "/localization/pose_twist_fusion_filter/kinematic_state",
    "C": "/localization/pose_twist_fusion_filter/kinematic_state",
    "D": "/core/state/odometry",
}
MATCH_SOURCES = {
    "A": (Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/ekf_ndt_omp_full2/output"),
          "/localization/ndt_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    "B": (Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output"),
          "/localization/ndt_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    "C": (Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-2/cuda_ndt_eskf_full4/output"),
          "/localization/ndt_pose", "geometry_msgs/msg/PoseWithCovarianceStamped"),
    "D": (Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-2/far_lio_full1/output"),
          "/sim2/far/lidar_measurement", "nav_msgs/msg/Odometry"),
}
GT_TOPIC = "/flyeagle/ground_truth"
LEVER = np.array([1.5, 0.0, 0.31])
R_NED_ENU = Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
R_NWU_ENU = Rotation.from_euler("z", 90, degrees=True)


def read_topic(uri, topic, type_name):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    typ = get_message(type_name)
    messages = []
    while reader.has_next():
        name, payload, _ = reader.read_next()
        if name == topic:
            messages.append(deserialize_message(payload, typ))
    return messages


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def stats(x):
    x = np.asarray(x)
    x = x[np.isfinite(x)]
    if not len(x):
        return {"n": 0}
    return {"n": int(len(x)), "rmse": float(np.sqrt(np.mean(x * x))),
            "mean": float(np.mean(x)), "median": float(np.median(x)),
            "abs_p50": float(np.percentile(np.abs(x), 50)),
            "abs_p95": float(np.percentile(np.abs(x), 95)),
            "abs_p99": float(np.percentile(np.abs(x), 99)),
            "abs_max": float(np.max(np.abs(x))),
            "positive_fraction": float(np.mean(x > 0))}


def interp_pose(times, positions, quats, query, max_gap):
    idx = np.searchsorted(times, query, side="right")
    idx = np.clip(idx, 1, len(times) - 1)
    gaps = times[idx] - times[idx - 1]
    valid = (query >= times[0]) & (query <= times[-1]) & (gaps <= max_gap)
    result_p = np.full((len(query), 3), np.nan)
    result_q = np.full((len(query), 4), np.nan)
    ii = np.flatnonzero(valid)
    for axis in range(3):
        result_p[ii, axis] = np.interp(query[ii], times, positions[:, axis])
    if len(ii):
        result_q[ii] = Slerp(times, Rotation.from_quat(quats))(query[ii]).as_quat()
    return result_p, result_q, valid


def segment_summary(mask, times, rotvec):
    if not np.any(mask):
        return {"samples": 0, "duration_s": 0.0}
    dt = np.diff(times)
    in_seg = mask[:-1] & mask[1:] & (dt < 0.03)
    return {
        "samples": int(mask.sum()),
        "duration_s": float(dt[in_seg].sum()),
        "geodesic_deg": stats(np.linalg.norm(rotvec[mask], axis=1) * 180 / np.pi),
        "body_rotation_vector_deg": {
            axis: stats(rotvec[mask, i] * 180 / np.pi)
            for i, axis in enumerate(("roll_x", "pitch_y", "yaw_z"))
        },
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--output", required=True)
    ap.add_argument("--summary-csv", required=True)
    ap.add_argument("--max-gap", type=float, default=0.030)
    args = ap.parse_args()
    max_gap = args.max_gap

    gt = read_topic(GT_BAG, GT_TOPIC, "geometry_msgs/msg/PoseStamped")
    gt_t = np.array([stamp(m.header) for m in gt])
    gt_raw_p = np.array([[m.pose.position.x, m.pose.position.y, m.pose.position.z] for m in gt])
    gt_raw_q = np.array([[m.pose.orientation.x, m.pose.orientation.y,
                          m.pose.orientation.z, m.pose.orientation.w] for m in gt])
    order = np.argsort(gt_t)
    gt_t, gt_raw_p, gt_raw_q = gt_t[order], gt_raw_p[order], gt_raw_q[order]
    gt_rot = R_NWU_ENU * Rotation.from_quat(gt_raw_q)
    gt_pos = R_NED_ENU.apply(gt_raw_p) - gt_rot.apply(LEVER)
    speed = np.linalg.norm(np.gradient(gt_pos[:, :2], gt_t, axis=0), axis=1)
    yaw = np.unwrap(gt_rot.as_euler("xyz")[:, 2])
    curvature = np.abs(np.gradient(yaw, gt_t) / np.maximum(speed, 0.5))

    outputs = {}
    for name, uri in RUNS.items():
        msgs = read_topic(uri, TOPICS[name], "nav_msgs/msg/Odometry")
        if not msgs:
            raise RuntimeError(f"no messages for {name}: {TOPICS[name]} in {uri}")
        ts, ps, qs = [], [], []
        for msg in msgs:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            ts.append(stamp(msg.header)); ps.append([p.x, p.y, p.z]); qs.append([q.x, q.y, q.z, q.w])
        ts, ps, qs = np.asarray(ts), np.asarray(ps), np.asarray(qs)
        order = np.argsort(ts)
        ts, ps, qs = ts[order], ps[order], qs[order]
        keep = np.r_[ts[1:] != ts[:-1], True]
        outputs[name] = (ts[keep], ps[keep], qs[keep], len(msgs))

    grid = gt_t.copy()
    samples = {}
    common = np.ones(len(grid), dtype=bool)
    for name, (ts, ps, qs, total) in outputs.items():
        p_i, q_i, valid = interp_pose(ts, ps, qs, grid, max_gap)
        samples[name] = (p_i, q_i, valid, total)
        common &= valid
    grid = grid[common]
    gi = np.searchsorted(gt_t, grid)
    gpos, grot = gt_pos[gi], gt_rot[gi]
    gs, gc = speed[gi], curvature[gi]
    static = gs < 0.2
    edges = np.diff(np.r_[False, static, False].astype(np.int8))
    static_windows = []
    for a, b in zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)):
        if b - a >= 200:
            static_windows.append((a, b))
    masks = {"all": np.ones(len(grid), bool), "static_all": static,
             "high_speed_bend": (gs >= 25.0) & (gc >= 0.005)}
    if static_windows:
        a, b = static_windows[0]
        masks["static_start"] = (np.arange(len(grid)) >= a) & (np.arange(len(grid)) < b)
        a, b = static_windows[-1]
        masks["static_end"] = (np.arange(len(grid)) >= a) & (np.arange(len(grid)) < b)

    report = {
        "contract": "GT Header grid; linear position and SO(3) Slerp estimator interpolation; maximum estimator bracketing interval is configured below. GT NED position -> ENU; fixed quaternion convention and local_origin -> base_link lever [1.5,0,0.31]m from SIM1_COORDINATE_CONTRACT.md. No fitted transform or time shift.",
        "orientation_error": "R_error_body = R_GT_base^-1 * R_est_base; report SO(3) geodesic norm and body-frame rotation-vector xyz components.",
        "max_output_bracket_gap_s": max_gap,
        "gt_grid_samples": int(len(gt_t)),
        "common_samples_all_four": int(len(grid)),
        "common_grid_duration_s": float(grid[-1] - grid[0]) if len(grid) > 1 else 0.0,
        "common_grid_interval_p50_p95_max_ms": np.percentile(np.diff(grid) * 1000, [50, 95, 100]).tolist() if len(grid) > 1 else [],
        "static_windows_speed_lt_0p2_mps_min_2s": [[float(grid[a]), float(grid[b-1]), int(b-a)] for a,b in static_windows],
        "groups": {},
    }
    for name, (ts, ps, qs, total) in outputs.items():
        p_i, q_i, valid, _ = samples[name]
        p = p_i[common]
        r_est = Rotation.from_quat(q_i[common])
        rv = (grot.inv() * r_est).as_rotvec()
        map_euler = (r_est * grot.inv()).as_euler("xyz")
        delta = p - gpos
        tangent = np.gradient(gpos[:, :2], grid, axis=0)
        tangent /= np.maximum(np.linalg.norm(tangent, axis=1)[:, None], 1e-9)
        lateral = np.column_stack((-tangent[:, 1], tangent[:, 0]))
        position = {
            "xy_m": stats(np.linalg.norm(delta[:, :2], axis=1)),
            "longitudinal_m": stats(np.sum(delta[:, :2] * tangent, axis=1)),
            "lateral_m": stats(np.sum(delta[:, :2] * lateral, axis=1)),
        }
        group = {"output_messages": int(total), "unique_output_headers": int(len(ts)),
                 "individually_interpolable_gt_grid_samples": int(valid.sum()),
                 "common_samples": int(len(grid)),
                 "common_duration_s": report["common_grid_duration_s"],
                 "coverage_of_gt_duration": float((grid[-1]-grid[0])/(gt_t[-1]-gt_t[0])) if len(grid)>1 else 0.0,
                 "position": position, "segments": {}}
        for label, mask in masks.items():
            seg = segment_summary(mask, grid, rv)
            seg["map_frame_left_error_euler_deg"] = {
                axis: stats(map_euler[mask, i] * 180 / np.pi)
                for i, axis in enumerate(("roll_x", "pitch_y", "yaw_z"))
            }
            body_delta = grot[mask].inv().apply(delta[mask])
            seg["position_error_body_axes_m"] = {
                axis: stats(body_delta[:, i])
                for i, axis in enumerate(("forward_x", "left_y", "up_z"))
            }
            seg["signed_gt_tangent_m"] = stats(np.sum(delta[mask, :2] * tangent[mask], axis=1))
            seg["signed_gt_lateral_m"] = stats(np.sum(delta[mask, :2] * lateral[mask], axis=1))
            group["segments"][label] = seg
        report["groups"][name] = group
    # Registration measurements have their own scan Header. Score those
    # measurements directly; never substitute a nearby filtered publication.
    report["registration_measurements"] = {}
    for name, (uri, topic, type_name) in MATCH_SOURCES.items():
        msgs = read_topic(uri, topic, type_name)
        mt, mp, mq = [], [], []
        for msg in msgs:
            if hasattr(msg, "pose") and hasattr(msg.pose, "pose"):
                pose = msg.pose.pose
            elif hasattr(msg, "pose") and hasattr(msg.pose, "position"):
                pose = msg.pose
            else:
                continue
            mt.append(stamp(msg.header))
            mp.append([pose.position.x, pose.position.y, pose.position.z])
            mq.append([pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w])
        mt, mp, mq = np.asarray(mt), np.asarray(mp), np.asarray(mq)
        order = np.argsort(mt)
        mt, mp, mq = mt[order], mp[order], mq[order]
        keep = np.r_[mt[1:] != mt[:-1], True]
        mt, mp, mq = mt[keep], mp[keep], mq[keep]
        valid = (mt >= gt_t[0]) & (mt <= gt_t[-1])
        gi = np.searchsorted(gt_t, mt, side="right").clip(1, len(gt_t)-1)
        valid &= (gt_t[gi] - gt_t[gi-1]) <= max_gap
        mt, mp, mq, gi = mt[valid], mp[valid], mq[valid], gi[valid]
        gtpi = np.column_stack([np.interp(mt, gt_t, gt_pos[:, k]) for k in range(3)])
        gtqi = Slerp(gt_t, gt_rot)(mt)
        match_r = Rotation.from_quat(mq)
        match_rv = (gtqi.inv() * match_r).as_rotvec()
        match_delta = mp - gtpi
        match_body_delta = gtqi.inv().apply(match_delta)
        nearest = np.searchsorted(gt_t, mt).clip(1, len(gt_t)-1)
        nearest -= (np.abs(mt-gt_t[nearest-1]) < np.abs(mt-gt_t[nearest]))
        match_speed = speed[nearest]
        match_curv = curvature[nearest]
        match_masks = {"all": np.ones(len(mt), bool),
                       "static": match_speed < 0.2,
                       "high_speed_bend": (match_speed >= 25.0) & (match_curv >= 0.005)}
        entry = {"topic": topic, "messages": len(msgs), "valid_gt_pairs": len(mt),
                 "all_position_error_body_axes_m": {
                     axis: stats(match_body_delta[:, i])
                     for i, axis in enumerate(("forward_x", "left_y", "up_z"))
                 },
                 "all_position_error_map_xyz_m": {
                     axis: stats(match_delta[:, i]) for i, axis in enumerate(("map_x", "map_y", "map_z"))
                 },
                 "first_five_after_common_init": [], "segments": {}}
        manifest_path = uri.parent / "manifest.json"
        init_path = uri.parent / "initial_pose.json"
        if init_path.exists():
            init_time = json.loads(init_path.read_text())["gt_header"]
        elif manifest_path.exists():
            init_time = json.loads(manifest_path.read_text())["init"]["gt_header"]
        else:
            init_time = float("-inf")
        first_valid = np.flatnonzero(mt >= init_time)
        for i in first_valid[:5]:
            entry["first_five_after_common_init"].append({
                "header_s": float(mt[i]),
                "body_error_xyz_m": match_body_delta[i].tolist(),
                "body_rotation_vector_deg": (match_rv[i] * 180 / np.pi).tolist(),
            })
        for label, mask in match_masks.items():
            seg = segment_summary(mask, mt, match_rv)
            seg["position_error_body_axes_m"] = {
                axis: stats(match_body_delta[mask, i])
                for i, axis in enumerate(("forward_x", "left_y", "up_z"))
            }
            entry["segments"][label] = seg
        report["registration_measurements"][name] = entry
    Path(args.output).write_text(json.dumps(report, indent=2))
    with Path(args.summary_csv).open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow([
            "group", "segment", "samples", "duration_s", "geodesic_rmse_deg",
            "roll_rmse_deg", "pitch_rmse_deg", "yaw_rmse_deg",
            "roll_abs_p95_deg", "pitch_abs_p95_deg", "yaw_abs_p95_deg",
            "map_left_roll_rmse_deg", "map_left_pitch_rmse_deg", "map_left_yaw_rmse_deg",
        ])
        for name, group in report["groups"].items():
            for segment, values in group["segments"].items():
                axes = values["body_rotation_vector_deg"]
                map_axes = values["map_frame_left_error_euler_deg"]
                writer.writerow([
                    name, segment, values["samples"], f"{values['duration_s']:.9f}",
                    f"{values['geodesic_deg']['rmse']:.9f}",
                    *(f"{axes[axis]['rmse']:.9f}" for axis in ("roll_x", "pitch_y", "yaw_z")),
                    *(f"{axes[axis]['abs_p95']:.9f}" for axis in ("roll_x", "pitch_y", "yaw_z")),
                    *(f"{map_axes[axis]['rmse']:.9f}" for axis in ("roll_x", "pitch_y", "yaw_z")),
                ])
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
