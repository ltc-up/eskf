#!/usr/bin/env python3
"""Summarize fixed-Scan/ROI/Seed frontend branch and perturbation experiments."""
import argparse
import csv
import math
from pathlib import Path


def read_csv(path):
    with Path(path).open(newline='') as f:
        return list(csv.DictReader(f))


def wrap_deg(x):
    return (x + 180.0) % 360.0 - 180.0


def quaternion_yaw(row, prefix):
    x, y, z, w = (float(row[prefix + k]) for k in ('qx', 'qy', 'qz', 'qw'))
    return math.degrees(math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def quaternion_pair(a, b):
    qa = [float(a['matched_q' + k]) for k in ('x', 'y', 'z', 'w')]
    qb = [float(b['matched_q' + k]) for k in ('x', 'y', 'z', 'w')]
    na = math.sqrt(sum(x*x for x in qa)); nb = math.sqrt(sum(x*x for x in qb))
    return [x/na for x in qa], [x/nb for x in qb]


def quaternion_angle_deg(a, b):
    qa, qb = quaternion_pair(a, b)
    dot = abs(sum(x*y for x, y in zip(qa, qb)))
    return math.degrees(2.0 * math.acos(max(-1.0, min(1.0, dot))))


def map_rotation_vector(a, b):
    """Log of q_a * inverse(q_b), expressed in map axes."""
    (ax, ay, az, aw), (bx, by, bz, bw) = quaternion_pair(a, b)
    x = -aw*bx + ax*bw - ay*bz + az*by
    y = -aw*by + ax*bz + ay*bw - az*bx
    z = -aw*bz - ax*by + ay*bx + az*bw
    w = aw*bw + ax*bx + ay*by + az*bz
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    n = math.sqrt(x*x + y*y + z*z)
    if n < 1e-14:
        return (0.0, 0.0, 0.0)
    angle = 2.0 * math.atan2(n, w)
    scale = angle / n
    return (x*scale, y*scale, z*scale)


def write_csv(path, rows, fields):
    with Path(path).open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--inputs', required=True)
    p.add_argument('--g1', required=True)
    p.add_argument('--g2', required=True)
    p.add_argument('--sensitivity', required=True)
    p.add_argument('--recovery', required=True)
    p.add_argument('--sensitivity-g2')
    p.add_argument('--recovery-g2')
    p.add_argument('--out-dir', required=True)
    a = p.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    inputs = {r['physical_frame_id']: r for r in read_csv(a.inputs)}

    comparisons = []
    for label, filename in [('small_gicp', a.g1), ('far_cuda_gicp', a.g2)]:
        for r in read_csv(filename):
            base = inputs[r['physical_frame_id']]
            dx = float(r['matched_x']) - float(base['matched_x'])
            dy = float(r['matched_y']) - float(base['matched_y'])
            dz = float(r['matched_z']) - float(base['matched_z'])
            angle = float(r['rotation_delta_deg'])
            comparisons.append({
                'backend': label, 'physical_frame_id': r['physical_frame_id'],
                'header_ns': r['header_ns'], 'valid': r['valid'],
                'converged': r['converged'], 'exit_reason': r['exit_reason'],
                'iterations': r['iterations'], 'correspondences': r['correspondences'],
                'elapsed_ms': r['elapsed_ms'], 'preprocess_ms': r['preprocess_ms'],
                'target_points': r['target_points'], 'delta_to_recorded_ndt_xy_m': math.hypot(dx, dy),
                'delta_to_recorded_ndt_z_m': dz, 'delta_to_recorded_ndt_rotation_deg': angle,
                'fitness_native': r['fitness'], 'score_native': r['match_score'],
            })
    write_csv(out / 'paired_frontend_comparison.csv', comparisons, list(comparisons[0]))

    for label, input_file, output_file in [('small_gicp', a.sensitivity, 'small_gicp_local_sensitivity_matrix.csv'), ('far_cuda_gicp', a.sensitivity_g2, 'far_cuda_gicp_local_sensitivity_matrix.csv')]:
        if not input_file:
            continue
        sens_rows = read_csv(input_file)
        mats = []
        for frame in sorted({r['physical_frame_id'] for r in sens_rows}):
            group = [r for r in sens_rows if r['physical_frame_id'] == frame]
            base = next(r for r in group if r['perturb_case'] == 'zero')
            trow = next(r for r in group if r['perturb_case'] == 'long_plus_0.1')
            lrow = next(r for r in group if r['perturb_case'] == 'lat_plus_0.1')
            tx = float(trow['seed_dx_map']); ty = float(trow['seed_dy_map'])
            tn = math.hypot(tx, ty); tx, ty = tx / tn, ty / tn
            lx = float(lrow['seed_dx_map']); ly = float(lrow['seed_dy_map'])
            ln = math.hypot(lx, ly); lx, ly = lx / ln, ly / ln
            axes = [
                ('long', 'long_plus_0.1', 'long_minus_0.1', 0.2),
                ('lat', 'lat_plus_0.1', 'lat_minus_0.1', 0.2),
                ('yaw', 'yaw_plus_0.5', 'yaw_minus_0.5', math.radians(1.0)),
            ]
            for axis, plus_name, minus_name, delta in axes:
                plus = next(r for r in group if r['perturb_case'] == plus_name)
                minus = next(r for r in group if r['perturb_case'] == minus_name)
                pair_ok = all(r['converged'] == '1' and r['valid'] == '1' for r in (plus, minus))
                ox = (float(plus['matched_x']) - float(minus['matched_x'])) / delta if pair_ok else math.nan
                oy = (float(plus['matched_y']) - float(minus['matched_y'])) / delta if pair_ok else math.nan
                rotvec = map_rotation_vector(plus, minus) if pair_ok else (math.nan, math.nan, math.nan)
                oyaw = rotvec[2] / delta if pair_ok else math.nan
                mats.append({
                    'physical_frame_id': frame, 'input_axis': axis, 'central_pair_converged': int(pair_ok),
                    'd_out_long_d_in': ox * tx + oy * ty,
                    'd_out_lateral_d_in': ox * lx + oy * ly,
                    'd_out_yaw_rad_d_in': oyaw,
                    'all_cases_converged': int(all(int(r['converged']) for r in group)),
                    'max_position_change_m': max(math.hypot(float(r['matched_x']) - float(base['matched_x']),
                        float(r['matched_y']) - float(base['matched_y'])) for r in group),
                    'max_yaw_change_deg': max(quaternion_angle_deg(r, base) for r in group),
                })
        write_csv(out / output_file, mats, list(mats[0]))

    for label, input_file, output_file in [('small_gicp', a.recovery, 'small_gicp_recovery_domain.csv'), ('far_cuda_gicp', a.recovery_g2, 'far_cuda_gicp_recovery_domain.csv')]:
        if not input_file:
            continue
        rec = read_csv(input_file)
        domain = []
        for frame in sorted({r['physical_frame_id'] for r in rec}):
            group = [r for r in rec if r['physical_frame_id'] == frame]
            base = next(r for r in group if r['perturb_case'] == 'zero')
            for r in group:
                dp = math.hypot(float(r['matched_x']) - float(base['matched_x']),
                                float(r['matched_y']) - float(base['matched_y']))
                dy = quaternion_angle_deg(r, base)
                domain.append({
                    'physical_frame_id': frame, 'perturb_case': r['perturb_case'],
                    'seed_dx_map_m': r['seed_dx_map'], 'seed_dy_map_m': r['seed_dy_map'],
                    'seed_dyaw_deg': r['seed_dyaw_deg'], 'converged': r['converged'],
                    'exit_reason': r['exit_reason'], 'iterations': r['iterations'],
                    'elapsed_ms': r['elapsed_ms'], 'output_delta_from_local_baseline_m': dp,
                    'output_rotation_delta_from_local_baseline_deg': dy,
                    'delta_to_recorded_ndt_branch_m': r['position_delta_m'],
                })
        write_csv(out / output_file, domain, list(domain[0]))


if __name__ == '__main__':
    main()
