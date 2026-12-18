"""Compare Loop32 or Loop44 GPS1 epochs against replay tracks at base_link."""
import argparse
import json
import sqlite3

import rosbag2_py
from pathlib import Path

import numpy as np
import csv
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message

p = argparse.ArgumentParser()
for name in ('run', 'bag', 'gps_csv', 'gps_npz'):
    p.add_argument(name, type=Path)
p.add_argument('--output', type=Path)
p.add_argument('--gps-ant1-x', type=float, default=3.247, help='GPS1 antenna x in base_link, metres')
p.add_argument('--live-profile', action='store_true', help='Use successful profile rows for an interim comparison while MCAP is open')
p.add_argument('--laps', type=Path, help='Loop44 fixed production gate selection JSON')
p.add_argument('--lap-scope', choices=('selected', 'all-usable'), default='selected',
               help='Primary preselected laps or explicit all-usable-lap sensitivity')
a = p.parse_args()
if a.output and (a.output.exists() or a.output.with_suffix('.csv').exists()):
    p.error('Refusing to overwrite existing evaluation outputs')
origin = 1763205419874260329 if a.laps else 1760962504771398879
raw = np.load(a.gps_npz)
gps_ns = np.rint(raw['gps1__timestamp'] * 1e9).astype('int64') - 75_000_000
g = np.genfromtxt(a.gps_csv, delimiter=",", names=True)
ref_ns = np.rint(g["timestamp"] * 1e9).astype('int64')
idx = np.clip(np.searchsorted(ref_ns, gps_ns), 1, len(ref_ns) - 1)
idx -= (abs(ref_ns[idx-1] - gps_ns) < abs(ref_ns[idx] - gps_ns))
reference = g[idx]
valid = (abs(ref_ns[idx] - gps_ns) <= 1500) & (reference["truth_valid"] == 1)
time = (gps_ns-origin)*1e-9
course = (time >= 215.8) & (time <= 765.8)
selected_laps = None
if a.laps:
    from evaluation_windows import resolve_laps, within_laps
    selected_laps = resolve_laps(json.loads(a.laps.read_text()), a.lap_scope)
    course = within_laps(gps_ns, selected_laps)
if not course.any():
    p.error('No GPS epochs inside declared evaluation windows')
posu = raw['gps1__posu']
horizontal = np.linalg.norm(posu[:, :2], axis=1)
g0 = course & valid & (raw['gps1__fix'] == 8) & (raw['gps1__numsats'] >= 12)
g0 &= (horizontal <= .5) & (posu[:, 2] <= 1) & (raw['gps1__velu'] <= 1)
rot = Rotation.from_quat(np.column_stack([reference[k] for k in ('base_qx','base_qy','base_qz','base_qw')]))
ant = np.column_stack([reference[k] for k in ('ant1_enu_x','ant1_enu_y','ant1_enu_z')])
truth = (ant - rot.apply([a.gps_ant1_x, 0, .583]))[:, :2]
# GPS-only consistency check. Check raw antenna displacement against
# GPS Doppler velocity on adjacent otherwise qualified epochs.
vel = raw['gps1__velned'][:, [1, 0]]
gps_dt = np.diff(time)
displacement_error = np.linalg.norm(
    np.diff(ant[:, :2], axis=0) - .5 * (vel[1:] + vel[:-1]) * gps_dt[:, None], axis=1)
jump = g0[:-1] & g0[1:] & (gps_dt <= .3) & (displacement_error > 2.)
g0 &= ~(np.r_[False, jump] | np.r_[jump, False])
g1 = g0 & (horizontal <= .15) & (posu[:, 2] <= .5)
g1 &= np.r_[False, g1[:-1] & (gps_dt <= .3)] & np.r_[g1[1:] & (gps_dt <= .3), False]

heading = rot.apply([1,0,0])[:, :2]
heading /= np.linalg.norm(heading, axis=1)[:,None]

db = sqlite3.connect(a.bag.as_uri()+'?mode=ro', uri=True)
pose_id, = db.execute("SELECT id FROM topics WHERE name='/localization/pose_with_covariance'").fetchone()
production = []
for data, in db.execute('SELECT data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ?',
                        (pose_id, int(gps_ns[course].min())-1000000000, int(gps_ns[course].max())+1000000000)):
    msg = deserialize_message(data, PoseWithCovarianceStamped)
    stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
    production.append((stamp, msg.pose.pose.position.x, msg.pose.pose.position.y))
def read_track(path, stamp, coordinates, selector=lambda row: True):
    with path.open() as handle:
        rows = csv.DictReader(handle)
        return [(int(row[stamp]), *(float(row[k]) for k in coordinates))
                for row in rows if row.get(stamp) and all(row.get(k) for k in coordinates) and selector(row)]

ekf = production
est = read_track(a.run/'seed_trace.csv','state_header_ns',('px','py','pz','qx','qy','qz','qw'))
states = np.array([row[1:] for row in est])
base = states[:,:3] - Rotation.from_quat(states[:,3:]).apply([1.465 if a.laps else -.044,.172,.0403])
eskf = [(row[0], *pos[:2]) for row,pos in zip(est,base)]
profile, = (a.run/'ndt_logs').glob('*.csv')
profile_rows = read_track(profile,'sensor_stamp_ns',('matching_total_ms','queue_drop_total'))
with (a.run/'event_trace.csv').open() as handle:
    lidar_events = [row for row in csv.DictReader(handle) if row['source']=='LIDAR']

if a.live_profile:
    ndt = read_track(profile,'sensor_stamp_ns',('ndt_x','ndt_y'),
                     lambda row: row['success']=='1' and row['measurement_valid']=='1')
else:
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(a.run/'ndt_capture'),storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/localization/ndt_pose']))
    ndt = []
    while reader.has_next():
        _, data, _ = reader.read_next()
        msg = deserialize_message(data,PoseWithCovarianceStamped)
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        ndt.append((stamp,msg.pose.pose.position.x,msg.pose.pose.position.y))


def interpolate(track, max_gap):
    unique = {t: (x,y) for t,x,y in track if np.isfinite(x) and np.isfinite(y)}
    stamp = np.array(sorted(unique),dtype='int64')
    if len(stamp)<2:
        return np.zeros_like(truth),np.zeros(len(truth),dtype=bool)
    pos = np.array([unique[t] for t in stamp])
    hi = np.clip(np.searchsorted(stamp, gps_ns), 1, len(stamp)-1)
    ok = (gps_ns >= stamp[0]) & (gps_ns <= stamp[-1]) & (stamp[hi]-stamp[hi-1] <= max_gap)
    xy = np.stack([np.interp(gps_ns-origin, stamp-origin, pos[:,c]) for c in (0,1)],axis=1)
    return xy-truth,ok

def metrics(values):
    return dict(rmse=float(np.sqrt(np.mean(values**2))),
                mean=float(values.mean()), std=float(values.std()), p50=float(np.quantile(abs(values),.5)),
                p95=float(np.quantile(abs(values),.95)), p99=float(np.quantile(abs(values),.99)),
                max=float(abs(values).max()))

tracks={'ESKF':interpolate(eskf,50_000_000),'NDT':interpolate(ndt,120_000_000),
        'production_EKF':interpolate(ekf,50_000_000)}
common=np.logical_and.reduce([ok for _,ok in tracks.values()])
speed=np.linalg.norm(raw['gps1__velned'][:,:2],axis=1)
yaw=np.unwrap(np.arctan2(heading[:,1],heading[:,0]))
dt=np.diff(time)
rate=np.full_like(time,np.nan)
adjacent = (dt > .1) & (dt <= .3) & course[:-1] & course[1:]
rate[1:] = np.divide(np.diff(yaw), dt, out=np.full_like(dt, np.nan), where=adjacent)
acc = np.full_like(time, np.nan)
acc[1:] = np.divide(np.diff(speed), dt, out=np.full_like(dt, np.nan), where=adjacent)
fast=speed>=25
result={'window': {'scope': a.lap_scope if a.laps else 'loop32_fixed',
                   'laps': selected_laps,
                   'duration_s': sum((l['end_ns']-l['start_ns'])*1e-9 for l in selected_laps)
                                 if a.laps else 550.},
        'gps_ant1_in_base_m':[a.gps_ant1_x,0,.583], 'ndt_source':'live_profile' if a.live_profile else 'recorded_ros_match', 'gps_raw_epochs':len(time),'course_raw_epochs':int(course.sum()),
        'raw_reference_alignment':int(valid.sum()), 'gps_jump_pairs_excluded':int(jump.sum()), 'ndt_profile_rows':len(profile_rows),
        'ndt_matching_ms':metrics(np.array([row[1] for row in profile_rows])),
        'ndt_queue_drop_max':max(row[2] for row in profile_rows),
        'lidar_events':len(lidar_events),
        'lidar_accepted':sum(row['accepted']=='1' for row in lidar_events),
        'last_state_header_ns':max(row[0] for row in est),
        'seconds_from_last_state_to_bag_last_record':((1763206337667237138 if a.laps else 1760963347473154051)-max(row[0] for row in est))*1e-9,
        'track_rows':{'ESKF':len(eskf),'NDT':len(ndt),'production_EKF':len(ekf)}}
for name,quality in [('G0',g0),('G1',g1)]:
    pair = quality & tracks['ESKF'][1] & tracks['production_EKF'][1]
    from evaluation_windows import coverage_lengths
    lengths = coverage_lengths(time, quality)
    result[name]={'qualified':int(quality.sum()), 'coverage_seconds':sum(lengths),
                  'longest_continuous_seconds':max(lengths,default=0.), 'paired':int((quality&common).sum()),
                  'qualified_epoch_fraction': float(quality.sum()/course.sum()),
                  'coverage_fraction': float(sum(lengths)/result['window']['duration_s']),
                  'eskf_ekf_common': {'n':int(pair.sum())}}
    if pair.any():
        for label in ('ESKF','production_EKF'):
            err=tracks[label][0]
            result[name]['eskf_ekf_common'][label]=metrics(np.linalg.norm(err[pair],axis=1))
    groups = [('all', np.ones_like(common)), ('speed_lt10', speed < 10),
              ('speed_10_to_25', (speed >= 10) & ~fast), ('speed_ge25', fast),
              ('fast_curve', fast & (abs(rate) >= .10)),
              ('fast_straight', fast & (abs(rate) < .04)),
              ('braking', acc < -2), ('accelerating', acc > 2)]
    groups += [(f'lap_{lap["id"]}', (gps_ns >= lap['start_ns']) & (gps_ns < lap['end_ns']))
               for lap in selected_laps or []]
    for key, group in groups:
        mask=quality&common&group
        result[name][key]={'n':int(mask.sum())}
        if not mask.any():
            continue
        for label,(err,_) in tracks.items():
            x,y=err.T
            forward=(err*heading).sum(axis=1)
            lateral=heading[:,0]*y-heading[:,1]*x
            result[name][key][label]={k:metrics(v[mask]) for k,v in
                [('xy',np.hypot(x,y)),('longitudinal',forward),('lateral',lateral)]}

output=json.dumps(result,indent=2)
if a.output:
    a.output.write_text(output+'\n')
    with a.output.with_suffix('.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['gps_raw_header_ns', 'gps_epoch_ns', 'course_seconds',
                         'g1', 'speed_m_s', 'yaw_rate_rad_s',
                         *[f'{label}_{component}_m' for label in tracks
                           for component in ('x','y','longitudinal','lateral')]])
        for i in np.flatnonzero(g0 & common):
            row = [int(gps_ns[i]+75_000_000), int(gps_ns[i]), time[i],
                   int(g1[i]), speed[i], rate[i]]
            for err,_ in tracks.values():
                x,y = err[i]
                east,north = heading[i]
                row.extend([x,y,east*x+north*y,east*y-north*x])
            writer.writerow(row)
print(output)
