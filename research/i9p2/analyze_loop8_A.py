#!/usr/bin/env python3
"""Offline audit of the completed Loop8 start-line A closed-loop MCAP."""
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
SEED = '/localization/eskf/seed_odom'
MATCH = '/localization/lidar_match'
LIDAR_DIAG = '/localization/eskf/lidar_observation'
STATE = '/eskf_state'
DIAGS = '/diagnostics'
TWIST_INS = '/localization/twist_estimator/twist_from_ins'
KISTLER = '/sensor/kistler/measurement'
WHEEL = '/vehicle/eav26_bsu/wheels_speed'
BASE_NS = 1791995938851263474


class ReaderContext:
    def __init__(self, reader):
        self.reader = reader

    def __getattr__(self, name):
        return getattr(self.reader, name)

    def __enter__(self):
        return self.reader

    def __exit__(self, *exc):
        return False


def ns(msg):
    h = msg.header.stamp
    return int(h.sec) * 1_000_000_000 + int(h.nanosec)


def reader(uri, topics):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(uri), storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    selected = [t for t in topics if t in types]
    r.set_filter(rosbag2_py.StorageFilter(topics=selected))
    return ReaderContext(r), {t: get_message(types[t]) for t in selected}


def diag_map(status):
    return {kv.key: kv.value for kv in status.values}


def status_level(level):
    return int(level[0]) if isinstance(level, (bytes, bytearray)) else int(level)


def vector(text, n=6):
    try:
        a = np.fromstring(text.replace('\n', ' '), sep=' ')
        return a[:n] if len(a) >= n else np.full(n, np.nan)
    except Exception:
        return np.full(n, np.nan)


def ffloat(value, default=float('nan')):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def first_token(text):
    tokens = str(text).split()
    return tokens[0] if tokens else 'nan'


def quantiles(a):
    a = np.asarray(a, dtype=float)
    a = a[np.isfinite(a)]
    if not len(a):
        return {'count': 0}
    return {'count': int(len(a)), 'p50': float(np.percentile(a, 50)),
            'p95': float(np.percentile(a, 95)), 'p99': float(np.percentile(a, 99)),
            'max': float(np.max(a)), 'mean': float(np.mean(a))}


def pose_record(m):
    p = m.pose.pose.position
    q = m.pose.pose.orientation
    v = m.twist.twist.linear
    return (ns(m), p.x, p.y, p.z, q.x, q.y, q.z, q.w,
            v.x, v.y, v.z, m.header.frame_id, m.child_frame_id)


def collect_output(uri, outdir):
    topics = [ODOM, SEED, MATCH, LIDAR_DIAG, STATE, DIAGS, TWIST_INS, KISTLER, WHEEL]
    r, ty = reader(uri, topics)
    poses, seeds, matches, obs = [], [], [], []
    states, state_transitions = Counter(), []
    source_final = {}
    input_counts = Counter()
    match_ids = Counter()
    diag_ids = Counter()
    header_mismatch = 0
    last_state = None
    match_by_id = {}
    diag_by_id = {}
    quality = Counter()
    reasons = Counter()
    backends = Counter()
    recoveries = Counter()
    accepted = 0
    bad_ids = 0
    with r:
        while r.has_next():
            topic, data, recv = r.read_next()
            m = deserialize_message(data, ty[topic])
            if topic == ODOM:
                poses.append(pose_record(m))
            elif topic == SEED:
                seeds.append(pose_record(m))
            elif topic == STATE:
                s = m.data
                states[s] += 1
                if s != last_state:
                    state_transitions.append((ns(m) if hasattr(m, 'header') else recv, s))
                    last_state = s
            elif topic == MATCH:
                t = ns(m.pose)
                oid = int(m.observation_id)
                match_ids[oid] += 1
                backends[m.backend] += 1
                match_by_id[oid] = (t, bool(m.matcher_valid), bool(m.converged),
                                    bool(m.fitness_available), float(m.fitness),
                                    bool(m.score_available), float(m.score),
                                    bool(m.correspondences_available), int(m.correspondences),
                                    m.pose.pose.pose.position.x, m.pose.pose.pose.position.y,
                                    m.pose.pose.pose.position.z)
            elif topic == LIDAR_DIAG:
                for st in m.status:
                    if st.name != 'eskf_localizer/lidar_observation':
                        continue
                    kv = diag_map(st)
                    try:
                        oid = int(kv.get('observation_id', '-1'))
                    except ValueError:
                        oid = -1
                    t = int(kv.get('header_ns', '0'))
                    reason = kv.get('acceptance_reason', st.message)
                    did = kv.get('event_id', '')
                    diag_ids[oid] += 1
                    reasons[reason] += 1
                    quality[kv.get('quality', 'missing')] += 1
                    recoveries[kv.get('recovery_requested', 'missing')] += 1
                    accepted += reason.startswith('ACCEPT')
                    diag_by_id[oid] = (t, reason, kv)
                    inn = vector(kv.get('raw_innovation', ''), 6)
                    # Keep explicit semantics: in legacy mode raw_nis is not actual NIS.
                    obs.append((oid, t, did, st.message, status_level(st.level), reason,
                                kv.get('quality', ''), kv.get('quality_reason', ''),
                                kv.get('fusion_state', ''), kv.get('recovery_requested', ''),
                                int(kv.get('dimension', '0') or 0),
                                ffloat(kv.get('nis', 'nan')),
                                ffloat(kv.get('raw_nis', 'nan')),
                                ffloat(kv.get('reference_gate_statistic', 'nan')),
                                ffloat(kv.get('inflation_multiplier', 'nan')),
                                ffloat(kv.get('fitness', 'nan')),
                                ffloat(kv.get('match_score', 'nan')),
                                int(kv.get('correspondences', '0') or 0),
                                *inn, ffloat(first_token(kv.get('base_R', 'nan'))),
                                ffloat(first_token(kv.get('update_R', 'nan'))),
                                int(kv.get('frontier_before_ns', '0') or 0),
                                int(kv.get('frontier_after_ns', '0') or 0)))
            elif topic == DIAGS:
                for st in m.status:
                    if st.name.startswith('eskf_localizer/') and not st.name.startswith('eskf_localizer/receive/'):
                        source_final[st.name] = {'message': st.message, 'level': status_level(st.level),
                                                 **diag_map(st)}
            elif topic in (TWIST_INS, KISTLER, WHEEL):
                input_counts[topic] += 1

    # Pair atomic match and observation by physical ID, then verify Header identity.
    paired = 0
    for oid, match in match_by_id.items():
        diag = diag_by_id.get(oid)
        if diag is None:
            continue
        paired += 1
        if match[0] != diag[0]:
            header_mismatch += 1
    duplicate_match_ids = sum(n - 1 for n in match_ids.values() if n > 1)
    duplicate_diag_ids = sum(n - 1 for n in diag_ids.values() if n > 1)
    unmatched_match = len(set(match_ids) - set(diag_ids))
    unmatched_diag = len(set(diag_ids) - set(match_ids))

    outdir.mkdir(parents=True, exist_ok=True)
    pose_header = ['header_ns', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw', 'vx', 'vy', 'vz', 'frame', 'child_frame']
    for name, rows in [('A_odometry.csv', poses), ('A_seed.csv', seeds)]:
        with (outdir / name).open('w', newline='') as f:
            w = csv.writer(f); w.writerow(pose_header); w.writerows(rows)
    obs_header = ['observation_id','header_ns','event_id','status_message','level','reason','quality','quality_reason','fusion_state','recovery_requested','dimension','nis','raw_nis','reference_gate_statistic','inflation_multiplier','fitness','match_score','correspondences','innov_x','innov_y','innov_z','innov_rx','innov_ry','innov_rz','base_R_xx','update_R_xx','frontier_before_ns','frontier_after_ns']
    with (outdir / 'A_lidar_observations.csv').open('w', newline='') as f:
        w=csv.writer(f); w.writerow(obs_header); w.writerows(sorted(obs,key=lambda x:x[1]))
    od = np.asarray(poses, dtype=object)
    if len(od):
        p = np.asarray(od[:,1:4], dtype=float)
        v = np.asarray(od[:,8:11], dtype=float)
        speed = np.linalg.norm(v[:,:2], axis=1)
        xy_step = np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1)
        dt = np.diff(np.asarray(od[:,0],dtype=np.int64))/1e9
    else:
        speed=xy_step=dt=np.array([])
    summary = {
        'output_odom_count':len(poses), 'seed_count':len(seeds),
        'match_count':sum(match_ids.values()), 'observation_diagnostic_count':sum(diag_ids.values()),
        'unique_match_id_count':len(match_ids), 'unique_diagnostic_id_count':len(diag_ids),
        'duplicate_match_ids':duplicate_match_ids, 'duplicate_diagnostic_ids':duplicate_diag_ids,
        'unmatched_match_ids':unmatched_match, 'unmatched_diagnostic_ids':unmatched_diag,
        'paired_by_id':paired, 'header_mismatch_count':header_mismatch,
        'acceptance_reason_counts':dict(reasons), 'quality_counts':dict(quality),
        'backend_counts':dict(backends), 'recovery_requested_counts':dict(recoveries),
        'state_message_counts':dict(states), 'state_transitions':state_transitions,
        'input_message_counts':dict(input_counts), 'latest_source_diagnostics':source_final,
        'odom_time_header_sec':[float(poses[0][0]-BASE_NS)/1e9, float(poses[-1][0]-BASE_NS)/1e9] if poses else [],
        'output_speed_mps':quantiles(speed), 'output_dt_ms':quantiles(dt*1000),
        'output_step_m_10ms':quantiles(xy_step),
        'source_pose_count':0,
    }
    (outdir / 'A_lifecycle_summary.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False)+'\n')
    return summary


def compare_reference(source_bag, outdir):
    ref_path=outdir/'production_reference.csv'
    if ref_path.exists():
        a=np.genfromtxt(ref_path,delimiter=',',names=True,dtype=None,encoding=None)
        ref=list(zip(a['header_ns'].astype(np.int64),a['x'].astype(float),
                     a['y'].astype(float),a['z'].astype(float)))
    else:
        r, ty = reader(source_bag,[ODOM])
        ref=[]
        with r:
            typ=ty[ODOM]
            while r.has_next():
                topic,data,_=r.read_next()
                m=deserialize_message(data,typ)
                p=m.pose.pose.position
                ref.append((ns(m),p.x,p.y,p.z))
        with ref_path.open('w',newline='') as f:
            w=csv.writer(f); w.writerow(['header_ns','x','y','z']); w.writerows(ref)
    est=np.genfromtxt(outdir/'A_odometry.csv',delimiter=',',names=True,dtype=None,encoding=None)
    et=est['header_ns'].astype(np.int64); ep=np.c_[est['x'],est['y'],est['z']].astype(float)
    rt=np.array([x[0] for x in ref],dtype=np.int64); rp=np.array([x[1:4] for x in ref],dtype=float)
    idx=np.clip(np.searchsorted(rt,et),1,len(rt)-1)
    choose=np.where(np.abs(rt[idx-1]-et)<np.abs(rt[idx]-et),idx-1,idx)
    dt=np.abs(rt[choose]-et)/1e6
    delta=ep-rp[choose]; xy=np.linalg.norm(delta[:,:2],axis=1)
    sec=(et-BASE_NS)/1e9
    result={'source_production_pose_count':len(ref),'matched_estimate_count':len(et),
            'nearest_header_delta_ms':quantiles(dt),'xy_disagreement_m':quantiles(xy),
            'z_disagreement_m':quantiles(np.abs(delta[:,2]))}
    for lim in [10,50,100,200]:
        ii=np.flatnonzero(xy>lim)
        result[f'first_over_{lim}m_sec']=float(sec[ii[0]]) if len(ii) else None
    if len(xy):
        im=int(np.argmax(xy)); result['max_disagreement_sec']=float(sec[im]); result['max_disagreement_m']=float(xy[im])
    # One-second bins expose the first deviation and whether it persists.
    bins=[]
    for s in np.arange(np.floor(sec[0]), np.ceil(sec[-1]), 1.):
        m=(sec>=s)&(sec<s+1)
        if m.any(): bins.append((s,float(np.median(xy[m])),float(np.percentile(xy[m],95)),float(np.max(xy[m]))))
    with (outdir/'A_vs_production_1s.csv').open('w',newline='') as f:
        w=csv.writer(f);w.writerow(['bag_sec','xy_p50_m','xy_p95_m','xy_max_m']);w.writerows(bins)
    (outdir/'A_reference_comparison.json').write_text(json.dumps(result,indent=2)+'\n')
    return result


def main():
    ap=argparse.ArgumentParser()
    ap.add_argument('--mcap',default='/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9p2_closed_loop_2026-12-05/replays/A_startline_full_loop8_after_reboot/ros_outputs')
    ap.add_argument('--source-bag',default='/media/ltc/T7/loop8_loc')
    ap.add_argument('--outdir',default='/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9p2_closed_loop_2026-12-05/analysis/A_startline_full_loop8_after_reboot')
    a=ap.parse_args(); out=Path(a.outdir)
    s=collect_output(a.mcap,out); c=compare_reference(a.source_bag,out)
    s['source_pose_count']=c['source_production_pose_count']
    (out/'A_lifecycle_summary.json').write_text(json.dumps(s,indent=2,ensure_ascii=False)+'\n')
    print(json.dumps({'lifecycle':s,'production_reference_comparison':c},indent=2,ensure_ascii=False))

if __name__=='__main__': main()
