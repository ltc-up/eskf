#!/usr/bin/env python3
"""Summarize I8-P3 ROS closure recordings without modifying the source bag."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


ODOM = '/localization/pose_twist_fusion_filter/kinematic_state'
MATCH = '/localization/lidar_match'
NDT = '/localization/ndt_pose'
LIDAR_DIAG = '/localization/eskf/lidar_observation'
CLOCK = '/clock'


def stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def qstats(values):
    a = np.asarray(values, dtype=float)
    a = a[np.isfinite(a)]
    if not a.size:
        return None
    q = np.quantile(a, [.5, .95, .99])
    return {'count': int(a.size), 'p50': float(q[0]), 'p95': float(q[1]),
            'p99': float(q[2]), 'max': float(np.max(a))}


def parse_vector(text, size=None):
    a = np.fromstring(text.replace(',', ' ').replace('\n', ' '), sep=' ')
    return a if size is None or a.size == size else np.array([])


def read_bag(uri):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    wanted = {ODOM, MATCH, NDT, LIDAR_DIAG, CLOCK}
    metadata = {t.name: t.type for t in reader.get_all_topics_and_types() if t.name in wanted}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(metadata)))
    types = {name: get_message(kind) for name, kind in metadata.items()}
    data = {'odom': [], 'matches': [], 'ndt': [], 'diagnostics': [], 'clock': []}
    while reader.has_next():
        topic, raw, record_ns = reader.read_next()
        msg = deserialize_message(raw, types[topic])
        if topic == CLOCK:
            data['clock'].append((int(record_ns), stamp_ns(msg.clock)))
        elif topic == ODOM:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            data['odom'].append([stamp_ns(msg.header.stamp), record_ns,
                                 p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                 v.x, v.y, v.z, w.x, w.y, w.z])
        elif topic == MATCH:
            p = msg.pose
            data['matches'].append({
                'id': int(msg.observation_id), 'stamp_ns': stamp_ns(p.header.stamp),
                'frame': p.header.frame_id, 'backend': msg.backend,
                'valid': bool(msg.matcher_valid), 'converged': bool(msg.converged),
                'fitness_available': bool(msg.fitness_available), 'fitness': float(msg.fitness),
                'score_available': bool(msg.score_available), 'score': float(msg.score),
                'correspondences_available': bool(msg.correspondences_available),
                'correspondences': int(msg.correspondences),
            })
        elif topic == NDT:
            data['ndt'].append((stamp_ns(msg.header.stamp), record_ns,
                                msg.header.frame_id, float(msg.pose.covariance[0])))
        else:
            ns = stamp_ns(msg.header.stamp)
            for status in msg.status:
                values = {v.key: v.value for v in status.values}
                data['diagnostics'].append({
                    'stamp_ns': ns, 'level': int(status.level[0]) if status.level else -1,
                    'message': status.message, 'values': values,
                })
    return data


def load_profile(path):
    rows = []
    if not path:
        return rows
    paths = [Path(path)] if Path(path).is_file() else sorted(Path(path).glob('lidar_ndt_runtime_profiling_*.csv'))
    for file in paths:
        with file.open(newline='') as stream:
            rows.extend(csv.DictReader(stream))
    return rows


def analyze(data, output, profile, reference_npz=None):
    output.mkdir(parents=True, exist_ok=True)
    matches = data['matches']
    diagnostics = data['diagnostics']
    odom = np.asarray(data['odom'], dtype=float)
    match_by_key = {(m['id'], m['stamp_ns']): m for m in matches}
    diag_by_key = {}
    for d in diagnostics:
        v = d['values']
        try:
            key = (int(v['observation_id']), int(v['header_ns']))
        except (KeyError, ValueError):
            continue
        diag_by_key[key] = d
    paired = [(m, diag_by_key.get((m['id'], m['stamp_ns']))) for m in matches]
    paired_count = sum(d is not None for _, d in paired)
    ndt_stamps = {row[0] for row in data['ndt']}
    out = {
        'recorded_counts': {k: len(data[k]) for k in ('odom', 'matches', 'ndt', 'diagnostics', 'clock')},
        'observation_id_unique': len({m['id'] for m in matches}),
        'match_backend': dict(Counter(m['backend'] for m in matches)),
        'match_frame': dict(Counter(m['frame'] for m in matches)),
        'matcher_valid': sum(m['valid'] for m in matches),
        'converged': sum(m['converged'] for m in matches),
        'fitness_available': sum(m['fitness_available'] for m in matches),
        'fitness_m2': qstats([m['fitness'] for m in matches if m['fitness_available']]),
        'native_score_available': sum(m['score_available'] for m in matches),
        'native_score_by_backend': {},
        'correspondences_available': sum(m['correspondences_available'] for m in matches),
        'correspondences': qstats([m['correspondences'] for m in matches if m['correspondences_available']]),
        'diagnostic_exact_id_header_pairs': paired_count,
        'diagnostic_missing_for_match': len(matches) - paired_count,
        'ndt_pose_header_pairs': sum(m['stamp_ns'] in ndt_stamps for m in matches),
        'ndt_pose_stamp_mismatches': sum(m['stamp_ns'] not in ndt_stamps for m in matches),
        'diagnostic_message': dict(Counter(d['message'] for d in diagnostics)),
        'quality_grade': dict(Counter(d['values'].get('quality', 'missing') for d in diagnostics)),
        'quality_reason': dict(Counter(d['values'].get('quality_reason', d['message']) for d in diagnostics)),
        'fusion_state': dict(Counter(d['values'].get('fusion_state', 'missing') for d in diagnostics)),
        'recovery_requested': sum(d['values'].get('recovery_requested') == 'true' for d in diagnostics),
        'reference_statistic': qstats([float(d['values']['reference_statistic']) for d in diagnostics
                                       if d['values'].get('reference_statistic', '').replace('.', '', 1).replace('-', '', 1).isdigit()]),
        'actual_nis': qstats([float(d['values']['nis']) for d in diagnostics
                              if d['values'].get('nis', '').replace('.', '', 1).replace('-', '', 1).isdigit()]),
        'ndt_runtime_profile_rows': len(profile),
    }
    for backend in sorted({m['backend'] for m in matches}):
        out['native_score_by_backend'][backend] = qstats(
            [m['score'] for m in matches if m['backend'] == backend and m['score_available']])

    def diagnostic_vector(key, size):
        return [a for d in diagnostics
                if (a := parse_vector(d['values'].get(key, ''), size)).size == size]

    update_rs = diagnostic_vector('update_R', 36)
    raw_residuals = diagnostic_vector('raw_innovation', 6)
    gains = diagnostic_vector('kalman_gain', 90)
    header_corrections = diagnostic_vector('header_joseph_dp_map', 3)
    if update_rs:
        rdiag = np.stack([a.reshape(6, 6).diagonal() for a in update_rs])
        out['actual_R_position_variance_m2'] = {
            axis: qstats(rdiag[:, i]) for i, axis in enumerate(('x', 'y', 'z'))}
        out['actual_R_attitude_stddev_deg'] = {
            axis: qstats(np.rad2deg(np.sqrt(np.maximum(rdiag[:, i], 0.0))))
            for i, axis in enumerate(('roll', 'pitch', 'yaw'), start=3)}
    if raw_residuals:
        residuals = np.stack(raw_residuals)
        out['raw_innovation_position_m'] = {
            axis: qstats(residuals[:, i]) for i, axis in enumerate(('x', 'y', 'z'))}
        out['raw_innovation_attitude_rad'] = {
            axis: qstats(residuals[:, i]) for i, axis in enumerate(('roll', 'pitch', 'yaw'), start=3)}
    if gains:
        kmat = np.stack([a.reshape(15, 6) for a in gains])
        out['position_state_gain_diagonal'] = {
            axis: qstats(kmat[:, i, i]) for i, axis in enumerate(('x', 'y', 'z'))}
        out['attitude_state_gain_diagonal'] = {
            axis: qstats(kmat[:, i + 6, i + 3]) for i, axis in enumerate(('roll', 'pitch', 'yaw'))}
    if header_corrections:
        corr = np.stack(header_corrections)
        out['header_joseph_position_correction_m'] = {
            axis: qstats(corr[:, i]) for i, axis in enumerate(('east', 'north', 'up'))}
        out['header_joseph_position_correction_abs_m'] = {
            axis: qstats(np.abs(corr[:, i])) for i, axis in enumerate(('east', 'north', 'up'))}

    # NDT profile carries queueing, backend, convergence, and per-frame time.
    if profile:
        for key, column in [('ndt_input_interval_ms', 'input_interval_ms'),
                            ('ndt_processed_interval_ms', 'processed_interval_ms'),
                            ('ndt_matching_total_ms', 'matching_total_ms'),
                            ('ndt_pcl_fitness_ms', 'pcl_fit_ms'),
                            ('ndt_seed_age_ms', 'seed_dt_ms')]:
            out[key] = qstats([float(r[column]) for r in profile
                               if r.get(column, '').replace('.', '', 1).replace('-', '', 1).isdigit()])
        out['ndt_profile_backend'] = dict(Counter(r['backend'] for r in profile))
        out['ndt_queue_drop_total_max'] = max((int(r.get('queue_drop_total', 0)) for r in profile), default=0)
        out['ndt_failed_frames'] = sum(r.get('success') == '0' for r in profile)

    # Per-observation CSV preserves the vectors needed to inspect real corrections.
    columns = ['id', 'stamp_ns', 'backend', 'matcher_valid', 'converged', 'fitness_available',
               'fitness', 'score_available', 'score', 'correspondences', 'diag_level',
               'diag_message', 'quality', 'quality_reason', 'fusion_state', 'reference_statistic',
               'nis', 'dimension', 'raw_innovation', 'base_R', 'update_R', 'reference_R',
               'kalman_gain', 'header_joseph_dp_map',
               'frontier_delta_including_propagation_and_replay']
    with (output / 'observations.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for m, d in paired:
            row = {k: m.get(k, '') for k in columns}
            if d:
                v = d['values']
                row.update({'diag_level': d['level'], 'diag_message': d['message']})
                row.update({k: v.get(k, '') for k in columns if k in v})
            writer.writerow(row)

    if odom.size:
        stamps = odom[:, 0].astype(np.int64)
        dt = np.diff(stamps) * 1e-9
        moving = (dt > .002) & (dt < .030) & (np.linalg.norm(odom[:-1, 9:11], axis=1) > 5.0)
        dp = np.diff(odom[:, 2:5], axis=0)
        qnorm = np.linalg.norm(odom[:, 5:9], axis=1)
        out['odom_frame'] = 'map'
        out['odom_header_span_s'] = float((stamps[-1] - stamps[0]) * 1e-9)
        out['odom_duplicate_header'] = int(np.count_nonzero(dt == 0))
        out['odom_reversed_header'] = int(np.count_nonzero(dt < 0))
        out['odom_rate_hz'] = float((len(odom) - 1) / max((stamps[-1] - stamps[0]) * 1e-9, 1e-9))
        out['odom_header_interval_ms'] = qstats(dt[dt > 0] * 1000)
        out['odom_xy_position_step_m'] = qstats(np.linalg.norm(dp[:, :2], axis=1))
        out['odom_quaternion_norm_error'] = qstats(np.abs(qnorm - 1.0))
        clock = np.asarray(data['clock'], dtype=np.int64)
        if clock.shape[0] > 1:
            sim_at_record = np.interp(odom[:, 1], clock[:, 0], clock[:, 1])
            out['odom_state_age_ms'] = qstats((sim_at_record - odom[:, 0]) * 1e-6)
        # Motion continuity metrics mirror the I8-P1 analysis and are not accuracy truth.
        try:
            from scipy.spatial.transform import Rotation
            rot = Rotation.from_quat(odom[:, 5:9])
            v_world = rot.apply(odom[:, 9:12])
            expected = .5 * (v_world[1:] + v_world[:-1]) * dt[:, None]
            residual_body = rot[:-1].inv().apply(dp - expected)
            lateral = np.abs(residual_body[moving, 1]) * 1000
            out['lateral_position_velocity_residual_mm'] = qstats(lateral)
            dyaw = (rot[:-1].inv() * rot[1:]).as_rotvec()
            gyro_expected = .5 * (odom[1:, 12:15] + odom[:-1, 12:15]) * dt[:, None]
            out['attitude_angular_rate_residual_mrad'] = qstats(
                np.linalg.norm((dyaw - gyro_expected)[moving], axis=1) * 1000)
            accel = np.diff(v_world, axis=0) / np.maximum(dt[:, None], 1e-9)
            jerk = np.diff(accel, axis=0) / np.maximum(dt[1:, None], 1e-9)
            jerk_ok = moving[1:] & moving[:-1]
            if len(jerk):
                out['jerk_m_s3'] = qstats(np.linalg.norm(jerk[jerk_ok], axis=1))
        except ImportError:
            pass

    if reference_npz and odom.size:
        ref = np.load(reference_npz)['odom']
        ref_t = ref[:, 0].astype(np.int64)
        keep = (odom[:, 0] >= ref_t[0]) & (odom[:, 0] <= ref_t[-1])
        candidate = odom[keep]
        if len(candidate):
            positions = np.column_stack([np.interp(candidate[:, 0], ref_t, ref[:, i]) for i in (2, 3, 4)])
            delta = candidate[:, 2:5] - positions
            out['production_ekf_relative_difference_m'] = {
                'aligned_count': int(len(candidate)),
                'note': 'trajectory disagreement only; original EKF is not independent ground truth',
                'horizontal_norm_m': qstats(np.linalg.norm(delta[:, :2], axis=1)),
                'east_m': qstats(delta[:, 0]), 'north_m': qstats(delta[:, 1]),
            }
    (output / 'metrics.json').write_text(json.dumps(out, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps(out, indent=2, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', required=True, type=Path, help='rosbag2 MCAP directory')
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--ndt-profile', type=Path)
    parser.add_argument('--reference-npz', type=Path)
    args = parser.parse_args()
    data = read_bag(args.bag)
    analyze(data, args.out, load_profile(args.ndt_profile), args.reference_npz)


if __name__ == '__main__':
    main()
