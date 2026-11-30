#!/usr/bin/env python3
"""Compare isolated FAR-LIO and production A on common 100 Hz base_link slots.

The FAR-LIO input trace lacks original NDT covariance and unselected raw
sensor channels. Results are exploratory and cannot qualify a production switch.
"""
import csv
import json
import math
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


LEVER = np.array([1.465, 0.172, 0.0403])


def read_a(path):
    rows = []
    last_t = None
    last = None
    with path.open(newline='') as f:
        for r in csv.DictReader(f):
            t = int(r['frontier_after_ns'])
            sample = [t] + [float(r[k]) for k in
                ('px', 'py', 'pz', 'vx', 'vy', 'vz', 'qx', 'qy', 'qz', 'qw',
                 'bgx', 'bgy', 'bgz', 'imu_wx', 'imu_wy', 'imu_wz')]
            if t != last_t and last is not None:
                rows.append(last)
            last_t, last = t, sample
    if last is not None:
        rows.append(last)
    return np.asarray(rows, dtype=float)


def read_far(path):
    columns = ('stamp_ns', 'px', 'py', 'pz', 'roll', 'pitch', 'yaw',
               'vx', 'vy', 'vz', 'wx', 'wy', 'wz', 'p_xx', 'p_yy', 'p_zz',
               'status', 'ndt_stamp_ns', 'ndt_age_s', 'ndt_uses', 'step_us',
               'R_x', 'R_y', 'R_z', 'R_yaw', 'res_d')
    with path.open(newline='') as f:
        return np.asarray([[float(r[k]) for k in columns] for r in csv.DictReader(f)]), columns


def interp(t, source_t, values):
    origin = source_t[0]
    return np.column_stack([np.interp((t-origin)*1e-9,
                                     (source_t-origin)*1e-9, values[:, i])
                            for i in range(values.shape[1])])


def interp_quat(t, source_t, q):
    ix = np.clip(np.searchsorted(source_t, t, side='right')-1, 0, len(source_t)-2)
    dt = source_t[ix+1]-source_t[ix]
    alpha = np.clip((t-source_t[ix])/dt, 0.0, 1.0)[:, None]
    q0 = q[ix].copy()
    q1 = q[ix+1].copy()
    q1[np.sum(q0*q1, axis=1)<0] *= -1
    out = q0*(1-alpha)+q1*alpha
    return out/np.linalg.norm(out, axis=1)[:, None]


def pct(values):
    v = np.asarray(values)
    v = v[np.isfinite(v)]
    return dict(zip(('p50', 'p95', 'p99', 'max'),
                    map(float, np.percentile(v, (50,95,99,100))))) if len(v) else None


def metrics(t, p, q, vb, omega, valid, speed_group, turn_group):
    rot = Rotation.from_quat(q)
    euler = rot.as_euler('xyz')
    yaw = np.unwrap(euler[:, 2])
    dt = np.diff(t)*1e-9
    dp = np.diff(p, axis=0)
    v_map = rot.apply(vb)
    v_mid = 0.5*(v_map[1:]+v_map[:-1])
    residual = dp-v_mid*dt[:, None]
    heading = 0.5*(yaw[1:]+yaw[:-1])
    lateral = np.column_stack((-np.sin(heading), np.cos(heading), np.zeros(len(heading))))
    forward = np.column_stack((np.cos(heading), np.sin(heading), np.zeros(len(heading))))
    mask = (dt > .0099) & (dt < .0101) & valid[1:] & valid[:-1]
    fast = mask & speed_group
    turn = mask & turn_group
    acceleration = np.diff(v_map, axis=0)/dt[:, None]
    jerk = np.diff(acceleration, axis=0)/dt[1:, None]
    pitch = euler[:,1]
    roll = euler[:,0]
    predicted_yaw_rate = (np.sin(roll)*omega[:,1]+np.cos(roll)*omega[:,2])/np.cos(pitch)
    yaw_rate_error = np.diff(yaw)/dt-0.5*(predicted_yaw_rate[1:]+predicted_yaw_rate[:-1])
    result = {}
    for label, m in [('all',mask),('fast_gt15',fast),('turn_gt_0p05radps',turn)]:
        result[label] = {
            'slots': int(np.sum(m)),
            'lateral_step_abs_m': pct(np.abs(np.sum(dp*lateral,axis=1)[m])),
            'lateral_pos_velocity_residual_abs_m': pct(np.abs(np.sum(residual*lateral,axis=1)[m])),
            'forward_pos_velocity_residual_abs_m': pct(np.abs(np.sum(residual*forward,axis=1)[m])),
            'three_d_pos_velocity_residual_m': pct(np.linalg.norm(residual[m],axis=1)),
            'yaw_rate_residual_abs_radps': pct(np.abs(yaw_rate_error[m])),
            'acceleration_norm_mps2': pct(np.linalg.norm(acceleration[m],axis=1)),
            'jerk_norm_mps3': pct(np.linalg.norm(jerk[np.flatnonzero(m[:-2])],axis=1)),
        }
    return result


def main(trace_path, far_path, output_dir):
    output_dir.mkdir(parents=True, exist_ok=True)
    a = read_a(trace_path)
    far, names = read_far(far_path)
    f = {name: far[:,i] for i,name in enumerate(names)}
    first = max(a[0,0], f['stamp_ns'][0])
    last = min(a[-1,0],f['stamp_ns'][-1])
    t = np.arange(math.ceil(first/1e7)*1e7, last, 1e7, dtype=np.float64)
    ap = interp(t,a[:,0],a[:,1:4]); av = interp(t,a[:,0],a[:,4:7])
    aq = interp_quat(t,a[:,0],a[:,7:11])
    aomega = interp(t,a[:,0],a[:,14:17]-a[:,11:14])
    ar = Rotation.from_quat(aq)
    ap_base = ap-ar.apply(np.broadcast_to(LEVER,ap.shape))
    av_body = ar.inv().apply(av)-np.cross(aomega,LEVER)
    fp = interp(t,f['stamp_ns'],far[:,1:4])
    fangles = interp(t,f['stamp_ns'],far[:,4:7])
    fq = Rotation.from_euler('xyz',fangles).as_quat()
    fv = interp(t,f['stamp_ns'],far[:,7:10])
    fw = interp(t,f['stamp_ns'],far[:,10:13])
    # Require a recent IMU event for both; do not hide FAR-LIO status warnings.
    a_ix=np.clip(np.searchsorted(a[:,0],t,side='right')-1,0,len(a)-1)
    valid=(t-a[a_ix,0] <= 0.05e9)
    a_speed=np.linalg.norm(av_body[:,:2],axis=1)
    speed_group=0.5*(a_speed[1:]+a_speed[:-1])>15
    a_yaw=np.unwrap(ar.as_euler('xyz')[:,2])
    turn_group=np.abs(np.diff(a_yaw)/np.diff(t)*1e9)>.05
    result = {
        'source': {'far_lib_commit':'ef20510316ad1f8dbf2e428e4a193f700493eccd',
                   'tam_common_commit':'4b19b608bdd8b6d6c60747e3fcfa1288399c3186'},
        'slots':len(t), 'valid_slots':int(valid.sum()),
        'A':metrics(t,ap_base,aq,av_body,aomega,valid,speed_group,turn_group),
        'FAR_LIO_Kinematic':metrics(t,fp,fq,fv,fw,valid,speed_group,turn_group),
        'far_status_counts':{str(int(v)):int(np.sum(f['status']==v)) for v in np.unique(f['status'])},
        'far_step_us':pct(f['step_us']),
        'far_ndt_age_s':pct(f['ndt_age_s']),
        'far_ndt_repeat_submission_fraction':float(np.mean(f['ndt_uses'][f['ndt_uses']>0]>1)),
        'far_ndt_R_x_m2':pct(f['R_x']),
        'far_ndt_R_yaw_rad2':pct(f['R_yaw']),
        'far_ndt_lateral_raw_residual_abs_m':pct(np.abs(f['res_d'])),
        'same_slot_far_minus_A_base_position_norm_m':pct(np.linalg.norm(fp-ap_base,axis=1)[valid]),
    }
    (output_dir/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    with (output_dir/'common_100hz.csv').open('w',newline='') as file:
        writer=csv.writer(file)
        writer.writerow(('stamp_ns','A_px','A_py','A_pz','A_vbx','A_vby','A_vbz',
                         'FAR_px','FAR_py','FAR_pz','FAR_vbx','FAR_vby','FAR_vbz'))
        for i in range(len(t)):
            writer.writerow((int(t[i]),*ap_base[i],*av_body[i],*fp[i],*fv[i]))
    print(json.dumps({k:v for k,v in result.items() if k!='A' and k!='FAR_LIO_Kinematic'},indent=2))


if __name__ == '__main__':
    if len(sys.argv)!=4:
        raise SystemExit('usage: analyze.py TRACE.csv FAR.csv OUTPUT_DIR')
    main(Path(sys.argv[1]),Path(sys.argv[2]),Path(sys.argv[3]))
