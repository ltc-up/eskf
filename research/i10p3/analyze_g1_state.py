#!/usr/bin/env python3
"""I10-P3 E3: extract G0/G1 static-window state, covariance and sensor evidence.

Reads a state-probe replay (state_trace.csv, event_trace.csv, extracted
lidar_observation.csv) plus the source Bosch IMU, and reports state snapshots,
window statistics, LiDAR innovation/gain allocation, Wheel innovation and the
gravity-compensated horizontal acceleration. Also closes the B1 displacement.
"""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

ORIGIN = 1791995938856317251
G = np.array([0.0, 0.0, -9.80665])
# extrinsics.imu_bosch in research/i10p2/config/eskf_calibrated_fixed.yaml:
# [1.465, 0.172, 0.0403, 0.0, 0.0, 1.0, 0.0] -> q=(0,0,1,0) = 180 deg about z,
# so Bosch accel/gyro reach the ESKF body frame as (-x,-y,z).
R_IMU_BOSCH = np.diag([-1.0, -1.0, 1.0])
SOURCE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05/replays')
RUNS = {'G0': 'G0_first_lap_live_20261205',
        'G1': 'G1_small_gicp_omp4_first_lap_live_20261205'}
SNAP = [270, 275, 280, 285, 289, 295, 300, 310, 400, 410, 413, 415, 416, 418, 420, 426, 435, 445, 450, 455, 460, 470]
WINDOWS = [(270, 280), (280, 300), (300, 410), (410, 415), (415, 420), (420, 450), (450, 470)]


def t_of(stamp):
    return (int(stamp) - ORIGIN) * 1e-9


def load_state(path):
    raw = np.loadtxt(path, delimiter=',', skiprows=1)
    t = (raw[:, 0] - ORIGIN) * 1e-9
    q = raw[:, 7:11]  # x,y,z,w
    x, y, z, w = q.T
    R = np.empty((len(t), 3, 3))
    R[:, 0, 0] = 1 - 2 * (y * y + z * z)
    R[:, 0, 1] = 2 * (x * y - z * w)
    R[:, 0, 2] = 2 * (x * z + y * w)
    R[:, 1, 0] = 2 * (x * y + z * w)
    R[:, 1, 1] = 1 - 2 * (x * x + z * z)
    R[:, 1, 2] = 2 * (y * z - x * w)
    R[:, 2, 0] = 2 * (x * z - y * w)
    R[:, 2, 1] = 2 * (y * z + x * w)
    R[:, 2, 2] = 1 - 2 * (x * x + y * y)
    p = raw[:, 1:4]
    v = raw[:, 4:7]
    bg = raw[:, 11:14]
    ba = raw[:, 14:17]
    P = raw[:, 17:17 + 225].reshape(len(t), 15, 15)
    roll = np.arctan2(R[:, 2, 1], R[:, 2, 2])
    pitch = np.arcsin(np.clip(-R[:, 2, 0], -1, 1))
    yaw = np.arctan2(R[:, 1, 0], R[:, 0, 0])
    vb = np.einsum('nji,nj->ni', R, v)
    return dict(t=t, p=p, v=v, vb=vb, R=R, q=q, bg=bg, ba=ba, P=P,
                roll=roll, pitch=pitch, yaw=yaw)


def nearest(st, T):
    return int(np.argmin(np.abs(st['t'] - T)))


def snapshot(st, T):
    i = nearest(st, T)
    P = st['P'][i]
    sd = np.sqrt(np.maximum(np.diag(P), 0))
    rec = dict(t=float(st['t'][i]),
               p=st['p'][i].tolist(), v=st['v'][i].tolist(), vb=st['vb'][i].tolist(),
               roll=math.degrees(st['roll'][i]), pitch=math.degrees(st['pitch'][i]),
               yaw=math.degrees(st['yaw'][i]),
               bg=st['bg'][i].tolist(), ba=st['ba'][i].tolist(),
               sigma_p=sd[0:3].tolist(), sigma_v=sd[3:6].tolist(),
               sigma_theta=np.degrees(sd[6:9]).tolist(),
               sigma_bg=sd[9:12].tolist(), sigma_ba=sd[12:15].tolist(),
               corr_v_theta=(P[3:6, 6:9] / np.outer(np.maximum(sd[3:6], 1e-12),
                                                    np.maximum(sd[6:9], 1e-12))).tolist(),
               corr_v_ba=(P[3:6, 12:15] / np.outer(np.maximum(sd[3:6], 1e-12),
                                                   np.maximum(sd[12:15], 1e-12))).tolist())
    return rec


def window_stats(st, a, b, imu):
    m = (st['t'] >= a) & (st['t'] <= b)
    idx = np.where(m)[0]
    if len(idx) < 2:
        return None
    i0, i1 = idx[0], idx[-1]
    dt = st['t'][i1] - st['t'][i0]
    dp = st['p'][i1] - st['p'][i0]
    dv = st['v'][i1] - st['v'][i0]
    slope = np.polyfit(st['t'][idx], st['v'][idx], 1)[0] if len(idx) > 1 else np.zeros(3)
    rec = dict(t0=float(st['t'][i0]), t1=float(st['t'][i1]), dt=float(dt),
               dvdt_fit=slope.tolist(),
               dp=dp.tolist(), dp_norm=float(np.linalg.norm(dp)),
               dv=dv.tolist(), dv_norm=float(np.linalg.norm(dv)),
               mean_v=float(np.mean(np.linalg.norm(st['v'][idx, :2], axis=1))),
               max_v=float(np.max(np.linalg.norm(st['v'][idx, :2], axis=1))),
               d_roll=math.degrees(st['roll'][i1] - st['roll'][i0]),
               d_pitch=math.degrees(st['pitch'][i1] - st['pitch'][i0]),
               d_yaw=math.degrees(np.remainder(st['yaw'][i1] - st['yaw'][i0], 2 * np.pi)),
               d_bg=(st['bg'][i1] - st['bg'][i0]).tolist(),
               d_ba=(st['ba'][i1] - st['ba'][i0]).tolist(),
               vb_mean=st['vb'][idx].mean(axis=0).tolist(),
               vb_absmax=np.abs(st['vb'][idx]).max(axis=0).tolist())
    if imu is not None:
        rec.update(imu_window(imu, st, a, b))
    return rec


def load_imu(group, t_lo, t_hi):
    from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    bag = SOURCE / RUNS[group] / 'ros_outputs/loop8_first_lap'
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag), storage_id='mcap'),
                ConverterOptions(input_serialization_format='cdr',
                                 output_serialization_format='cdr'))
    typ = get_message('sensor_msgs/msg/Imu')
    out = []
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic != '/sensor/bosch/imu':
            continue
        msg = deserialize_message(data, typ)
        t = (msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec - ORIGIN) * 1e-9
        if t < t_lo or t > t_hi:
            continue
        out.append((t, msg.linear_acceleration.x, msg.linear_acceleration.y,
                    msg.linear_acceleration.z))
    return np.array(out)


def imu_window(imu, st, a, b):
    m = (imu[:, 0] >= a) & (imu[:, 0] <= b)
    rows = imu[m]
    if len(rows) < 2:
        return {}
    t = rows[:, 0]
    j = np.searchsorted(st['t'], t).clip(0, len(st['t']) - 1)
    # nearest trace sample for orientation and accel bias
    prev = np.clip(j - 1, 0, len(st['t']) - 1)
    j = np.where(np.abs(st['t'][prev] - t) < np.abs(st['t'][j] - t), prev, j)
    f = rows[:, 1:4] @ R_IMU_BOSCH.T - st['ba'][j]
    aw = np.einsum('nij,nj->ni', st['R'][j], f) + G
    dt = np.diff(t)
    dv_imu = np.sum(0.5 * (aw[1:] + aw[:-1]) * dt[:, None], axis=0)
    tilt = np.degrees(np.arcsin(np.clip(np.linalg.norm(aw[:, :2], axis=1) / 9.80665, 0, 1)))
    return dict(imu_n=int(len(rows)),
                a_world_mean=aw.mean(axis=0).tolist(),
                a_horiz_mean_norm=float(np.linalg.norm(aw[:, :2].mean(axis=0))),
                a_horiz_rms=float(np.sqrt(np.mean(np.sum(aw[:, :2] ** 2, axis=1)))),
                dv_imu=dv_imu.tolist(),
                tilt_eq_deg_mean=float(tilt.mean()), tilt_eq_deg_p95=float(np.percentile(tilt, 95)))


def load_events(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            r['t'] = t_of(r['event_stamp_ns'])
            for k in ('accepted', 'replayed', 'revised', 'dx', 'dy', 'dz', 'nis',
                      'before_vx', 'before_vy', 'after_vx', 'after_vy',
                      'innovation0', 'innovation1', 'innovation2', 'innovation3',
                      'R0', 'R1', 'm0', 'm1'):
                r[k] = float(r[k])
            rows.append(r)
    return rows


def event_window(rows, a, b):
    sub = [r for r in rows if a <= r['t'] <= b]
    rec = dict(n=len(sub))
    if not sub:
        return rec
    acc = [r for r in sub if r['accepted'] > 0]
    rec.update(accepted=len(acc),
               reasons={},
               dv_p95=float(np.percentile([math.hypot(r['after_vx'] - r['before_vx'],
                                                     r['after_vy'] - r['before_vy'])
                                           for r in acc], 95)) if acc else None,
               dv_max=float(max(math.hypot(r['after_vx'] - r['before_vx'],
                                           r['after_vy'] - r['before_vy'])
                                for r in acc)) if acc else None,
               nis_p95=float(np.percentile([r['nis'] for r in acc if r['nis'] == r['nis']], 95))
               if acc else None)
    for r in sub:
        key = r['reason'] + ('/dim' + r['m0'].__str__() if r['source'] == 'LIDAR' else '')
        rec['reasons'][key] = rec['reasons'].get(key, 0) + 1
    return rec


def load_lidar(path):
    rows = []
    with open(path) as f:
        for r in csv.DictReader(f):
            v = json.loads(r['values_json'])
            t = t_of(v['header_ns'])
            rec = dict(t=t, reason=v.get('acceptance_reason', ''),
                       dim=int(float(v.get('dimension', '0') or 0)),
                       nis=float(v.get('nis', 'nan') or 'nan'),
                       raw_nis=float(v.get('raw_nis', 'nan') or 'nan'),
                       ref=float(v.get('reference_gate_statistic', 'nan') or 'nan'),
                       dp_map=v.get('header_joseph_dp_map'))
            for name, key in (('K', 'kalman_gain'), ('raw', 'raw_innovation')):
                try:
                    rec[name] = np.fromstring(v[key], sep=' ')
                except (KeyError, ValueError):
                    rec[name] = None
            rows.append(rec)
    return rows


def lidar_window(rows, a, b):
    sub = [r for r in rows if a <= r['t'] <= b]
    rec = dict(n=len(sub), reasons={})
    for r in sub:
        rec['reasons'][r['reason']] = rec['reasons'].get(r['reason'], 0) + 1
    acc = [r for r in sub if 'ACCEPT' in r['reason'] and r['K'] is not None]
    if acc:
        K = np.mean([r['K'].reshape(15, -1)[:, :6] if r['K'].size >= 90 else
                     np.full((15, 6), np.nan) for r in acc], axis=0)
        rec['K_mean'] = dict(v_from_p=np.round(K[3:6, 0:3], 4).tolist(),
                             v_from_att=np.round(K[3:6, 3:6], 4).tolist(),
                             att_from_att=np.round(K[6:9, 3:6], 4).tolist(),
                             bg_from_att=np.round(K[9:12, 3:6], 5).tolist(),
                             ba_from_att=np.round(K[12:15, 3:6], 5).tolist())
        dp = []
        for r in acc:
            try:
                m = np.fromstring(r['dp_map'], sep=' ')
                if m.size >= 3:
                    dp.append(np.linalg.norm(m[:3]))
            except (ValueError, TypeError):
                pass
        if dp:
            rec['dp_map_p95'] = float(np.percentile(dp, 95))
            rec['dp_map_max'] = float(np.max(dp))
        nis = [r['nis'] for r in acc if r['nis'] == r['nis']]
        if nis:
            rec['nis_p95'] = float(np.percentile(nis, 95))
    return rec


def lidar_timeline(rows, lo, hi, step=5.0):
    acc = [r for r in rows if lo <= r['t'] <= hi and 'ACCEPT' in r['reason']
           and r.get('raw') is not None and r['raw'].size >= 2]
    out = []
    b = lo
    while b < hi:
        sub = [r for r in acc if b <= r['t'] < b + step]
        rec = dict(t=round(b, 1), n=len(sub))
        if sub:
            inn = np.array([r['raw'][:2] for r in sub])
            nis = np.array([r['nis'] for r in sub])
            rec.update(inn_x_mean=float(inn[:, 0].mean()), inn_y_mean=float(inn[:, 1].mean()),
                       inn_xy_rms=float(np.sqrt((inn ** 2).sum(axis=1).mean())),
                       nis_p50=float(np.median(nis[np.isfinite(nis)])),
                       pos_frac=int((inn[:, 0] > 0).sum()), neg_frac=int((inn[:, 0] < 0).sum()),
                       pos_frac_y=int((inn[:, 1] > 0).sum()), neg_frac_y=int((inn[:, 1] < 0).sum()))
        out.append(rec)
        b += step
    return out


def b1_closure(path):
    ts, p, v = [], [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            t = t_of(r['header_ns'])
            if 270 <= t <= 310:
                ts.append(t)
                p.append([float(r['x']), float(r['y'])])
                v.append([float(r['vx']), float(r['vy'])])
    ts, p, v = np.array(ts), np.array(p), np.array(v)
    i0, i1 = np.argmin(abs(ts - 280)), np.argmin(abs(ts - 300))
    q = np.polyfit(ts - 280, p, 2)
    out = dict(t0=float(ts[i0]), t1=float(ts[i1]),
               p0=p[i0].tolist(), p1=p[i1].tolist(),
               v0=v[i0].tolist(), v1=v[i1].tolist(),
               disp=(p[i1] - p[i0]).tolist(),
               disp_norm=float(np.linalg.norm(p[i1] - p[i0])),
               a_fit=(2 * q[0]).tolist(), v0_fit=q[1].tolist(),
               theta_equiv_deg=float(np.degrees(np.arcsin(np.linalg.norm(2 * q[0]) / 9.80665))))
    # first time after 250 s that horizontal speed exceeds 0.05 m/s
    m = (ts > 250) & (np.linalg.norm(v, axis=1) > 0.05)
    out['v_gt_0p05_at'] = float(ts[np.argmax(m)]) if m.any() else None
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('group', choices=RUNS)
    ap.add_argument('run', type=Path)
    ap.add_argument('analysis', type=Path)
    ap.add_argument('out', type=Path)
    a = ap.parse_args()
    st = load_state(a.run / 'state_trace.csv')
    print(f'{a.group}: state rows {len(st["t"])}, t=[{st["t"][0]:.1f},{st["t"][-1]:.1f}]')
    imu = load_imu(a.group, 265, 475)
    print('IMU samples', len(imu))
    events = load_events(a.run / 'event_trace.csv') if (a.run / 'event_trace.csv').stat().st_size else []
    lidar = load_lidar(a.analysis / 'lidar_observation.csv')
    print('events', len(events), 'lidar diagnostics', len(lidar))
    result = dict(group=a.group, run=str(a.run), snapshots={}, windows={},
                  lidar_windows={}, wheel_windows={})
    for T in SNAP:
        result['snapshots'][f'{T:.0f}'] = snapshot(st, T)
    for lo, hi in WINDOWS:
        w = window_stats(st, lo, hi, imu)
        if w:
            result['windows'][f'{lo}-{hi}'] = w
        result['lidar_windows'][f'{lo}-{hi}'] = lidar_window(lidar, lo, hi)
        result['wheel_windows'][f'{lo}-{hi}'] = event_window(
            [r for r in events if r['source'] == 'WHEEL'], lo, hi)
    result['lidar_timeline'] = lidar_timeline(lidar, 280, 470)
    b1 = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p3_state_information_2026-12-05/analysis/'
              'R-G1_B1_attitude_only/odom.csv')
    if b1.is_file():
        result['b1_closure'] = b1_closure(b1)
    a.out.parent.mkdir(parents=True, exist_ok=True)
    a.out.write_text(json.dumps(result, indent=1))
    print(json.dumps({k: result[k] for k in ('windows', 'b1_closure')}, indent=1))


if __name__ == '__main__':
    main()
