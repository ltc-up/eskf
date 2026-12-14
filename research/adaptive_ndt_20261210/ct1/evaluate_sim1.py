#!/usr/bin/env python3
"""Same-Header CT0/CT-D/CT1/CT3 screen using existing SIM-1 MCAPs.

This is intentionally labelled a trajectory-stream screen, not an online
causal qualification: archived output MCAP recording times do not recover the
original ESKF event frontier at each 100 Hz state query.
"""
import argparse, csv, json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

from ct1_trajectory import Pose, covariance_information, ct_d, ct1, ct3

RUN=Path('/media/ltc/新加卷/autoeagle/SIM-1/eskf_ndt_omp_full2/output')
GTCSV=Path('/media/ltc/新加卷/autoeagle/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv')
OUT=Path('/media/ltc/新加卷/autoeagle/phase_ct1_continuous_trajectory_2026-12-14')
R_NED_ENU=Rotation.from_matrix([[0,1,0],[1,0,0],[0,0,-1]])
R_NWU_ENU=Rotation.from_euler('z',90,degrees=True)
LEVER=np.array([1.5,0.,0.31])

def read(bag, topic, typ):
    r=rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    r.set_filter(rosbag2_py.StorageFilter(topics=[topic])); a=[]
    while r.has_next():
        _,b,_=r.read_next(); a.append(deserialize_message(b,get_message(typ)))
    return a

def stamp(h): return h.stamp.sec*1_000_000_000+h.stamp.nanosec
def qof(m):
    q=m.pose.pose.orientation; return [q.x,q.y,q.z,q.w]
def pof(m):
    p=m.pose.pose.position; return [p.x,p.y,p.z]
def qstats(x):
    x=np.asarray(x); return {"count":int(len(x)),"rmse":float(np.sqrt(np.mean(x*x))),"p50":float(np.percentile(x,50)),"p95":float(np.percentile(x,95)),"p99":float(np.percentile(x,99)),"max":float(np.max(x))}

def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--lag-ms',type=float,default=200); ap.add_argument('--window-ms',type=float,default=300); a=ap.parse_args()
    gt_rows=list(csv.DictReader(GTCSV.open()))
    tg=np.array([int(r['header_ns']) for r in gt_rows],dtype=np.int64)
    pg=np.array([[float(r[k]) for k in ('x','y','z')] for r in gt_rows])
    qg=np.array([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in gt_rows])
    order=np.argsort(tg); tg=tg[order]; pg=pg[order]; qg=qg[order]
    odom=read(RUN,'/localization/eskf/seed_odom','nav_msgs/msg/Odometry')
    samples=[]
    for i,m in enumerate(odom):
        p=np.array(pof(m)); q=np.array(qof(m)); v=np.array([m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z])
        cov=np.asarray(m.pose.covariance, dtype=float).reshape(6,6)
        samples.append(Pose(stamp(m.header),p,q,v,i+1,covariance=cov,
                            information=covariance_information(cov)))
    lag=a.lag_ms*1e-3; window=a.window_ms*1e-3; rows=[]
    for i,s in enumerate(samples):
        now=s.stamp_ns
        # Offline reconstruction is a score-screen only. All methods consume
        # the same Header-stamped native stream and equal query target.
        # The frozen 0.5 s support fits inside a 60-sample causal cache at
        # this 100 Hz stream; avoid quadratic scans over the full history.
        history=samples[max(0,i-60):i+1]
        methods={"CT0":(ct_d(history,now,0.0),now),"CT-D":(ct_d(history,now,lag),now-int(lag*1e9)),
                 "CT1":(ct1(history,now,lag,window),now-int(lag*1e9)),
                 "CT3":(ct3(history,now,lag,window),now-int(lag*1e9))}
        row={"state_header_ns":now}
        for name,(est,score_ns) in methods.items():
            if est is None: continue
            j=int(np.searchsorted(tg,score_ns))
            if j==0 or j>=len(tg): continue
            alpha=(score_ns-tg[j-1])/(tg[j]-tg[j-1]); pgt=(1-alpha)*pg[j-1]+alpha*pg[j]
            rgt=Slerp([0.,1.],Rotation.from_quat([qg[j-1],qg[j]]))([alpha])[0]
            rerr=rgt.inv()*Rotation.from_quat(est.q_xyzw); ep=est.p-pgt
            row[f'{name}_score_header_ns']=score_ns; row[f'{name}_xy_m']=float(np.linalg.norm(ep[:2])); row[f'{name}_x_m']=float(ep[0]); row[f'{name}_y_m']=float(ep[1]); row[f'{name}_yaw_deg']=float(np.degrees(rerr.as_rotvec()[2])); row[f'{name}_rotation_deg']=float(np.degrees(rerr.magnitude())); row[f'{name}_n']=est.sample_count
            row.update({f'{name}_p{x}':float(est.p[j]) for j,x in enumerate('xyz')})
            row.update({f'{name}_q{x}':float(est.q_xyzw[j]) for j,x in enumerate('xyzw')})
            row.update({f'{name}_v{x}':float(est.v[j]) for j,x in enumerate('xyz')})
        rows.append(row)
    OUT.mkdir(parents=True,exist_ok=True)
    with (OUT/'sim1_per_query.csv').open('w',newline='') as f:
        fields=sorted({k for x in rows for k in x}); w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(rows)
    summary={"classification":"header-time trajectory-stream screen; NOT causal online qualification",
             "input_run":str(RUN),"state_samples":len(samples),"lag_s":lag,"window_s":window,
             "causal_visibility":"not reconstructible from MCAP recording time; no per-query online event frontier",
             "methods":{}}
    for name in methods:
        xy=[r[f'{name}_xy_m'] for r in rows if f'{name}_xy_m' in r]
        yaw=[abs(r[f'{name}_yaw_deg']) for r in rows if f'{name}_yaw_deg' in r]
        if xy: summary['methods'][name]={"xy_error_m":qstats(xy),"abs_yaw_error_deg":qstats(yaw),"scored":len(xy)}
    (OUT/'sim1_summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))

if __name__=='__main__': main()
