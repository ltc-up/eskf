#!/usr/bin/env python3
"""Header-time GT scoring and spatially paired SIM-1 EKF/ESKF comparison."""
import csv,json,math
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp

BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15'
GT=BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
RUNS={'ESKF':'SIM-1/eskf_ndt_omp_full2/output/output_0.mcap','production_EKF':'SIM-1/ekf_ndt_omp_full2/output/output_0.mcap'}
TOPIC='/localization/pose_twist_fusion_filter/kinematic_state'
def csvrows(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def read_odom(path):
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 types={x.name:x.type for x in r.get_all_topics_and_types()};cls=get_message(types[TOPIC]);out=[]
 while r.has_next():
  topic,data,_=r.read_next()
  if topic!=TOPIC:continue
  m=deserialize_message(data,cls);p=m.pose.pose.position;q=m.pose.pose.orientation
  h=m.header.stamp;out.append((h.sec*10**9+h.nanosec,np.array([p.x,p.y,p.z]),np.array([q.x,q.y,q.z,q.w])))
 if len(out)<1000:raise ValueError(f'{path}: unexpectedly few odometry outputs {len(out)}')
 out.sort(key=lambda x:x[0]);return out
def main():
 gr=csvrows(GT);tn=np.array([int(x['header_ns']) for x in gr],np.int64);tp=np.array([[float(x[k]) for k in ('x','y','z')] for x in gr]);tq=Rotation.from_quat([[float(x[k]) for k in ('qx','qy','qz','qw')] for x in gr]);
 v=np.gradient(tp,tn*1e-9,axis=0);speed=np.linalg.norm(v[:,:2],axis=1);yaw=tq.as_euler('xyz')[:,2];yaw_rate=np.gradient(np.unwrap(yaw),tn*1e-9);curv=np.divide(yaw_rate,speed,out=np.zeros_like(speed),where=speed>.5)
 s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(tp[:,:2],axis=0),axis=1))]
 slerp=Slerp(tn.astype(float),tq);rows=[]
 for method,rel in RUNS.items():
  samples=read_odom(BASE/rel);samples_all=len(samples);samples=[x for x in samples if tn[0]<=x[0]<=tn[-1]];times=np.array([x[0] for x in samples],np.int64);ep=np.array([x[1] for x in samples]);eq=Rotation.from_quat([x[2] for x in samples]);idx=np.searchsorted(tn,times,side='right');idx=np.clip(idx,1,len(tn)-1);a=(times-tn[idx-1])/(tn[idx]-tn[idx-1]);gp=tp[idx-1]*(1-a[:,None])+tp[idx]*a[:,None];gq=slerp(times.astype(float));gv=v[idx-1]*(1-a[:,None])+v[idx]*a[:,None];gs=speed[idx-1]*(1-a)+speed[idx]*a;gcurv=curv[idx-1]*(1-a)+curv[idx]*a;gyaw=yaw[idx-1]*(1-a)+yaw[idx]*a
  gt_body_v=gq.inv().apply(gv);beta=np.arctan2(gt_body_v[:,1],gt_body_v[:,0]);sample_yaw_rate=yaw_rate[idx-1]*(1-a)+yaw_rate[idx]*a
  for j,(stamp,p,q) in enumerate(samples):
   f=gq[j].apply([1.,0,0]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0]);d=p-gp[j];e=(gq[j].inv()*eq[j]).as_euler('xyz',degrees=True)
   rows.append({'method':method,'header_ns':int(stamp),'x':p[0],'y':p[1],'z':p[2],'gt_x':gp[j,0],'gt_y':gp[j,1],'gt_z':gp[j,2],'lateral_m':float(d@lat),'longitudinal_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),'yaw_error_deg':float(e[2]),'speed_mps':float(gs[j]),'curvature_inv_m':float(gcurv[j]),'yaw_rate_rad_s':float(sample_yaw_rate[j]),'gt_vx_body_mps':float(gt_body_v[j,0]),'gt_vy_body_mps':float(gt_body_v[j,1]),'gt_sideslip_beta_deg':float(np.degrees(beta[j])),'arc_s_m':float(s[idx[j]-1]*(1-a[j])+s[idx[j]]*a[j])})
 out=ARCH/'sim1_spatial';out.mkdir(parents=True,exist_ok=True)
 with (out/'header_scored_trajectories.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 # Spatial repeat bins require close XY and forward heading, and visits separated by >=30 s.
 bins={}
 for r in rows:
  # use GT route heading reconstructed from the local arc derivative, not estimator yaw
  gi=int(np.searchsorted(tn,int(r['header_ns'])));gi=max(1,min(gi,len(tn)-1));heading=math.atan2(tp[gi,1]-tp[gi-1,1],tp[gi,0]-tp[gi-1,0]);key=(round(r['gt_x']),round(r['gt_y']),round(heading/.35))
  bins.setdefault((r['method'],key),[]).append(r)
 cross=[]
 for (m,key),xs in bins.items():
  xs.sort(key=lambda z:z['header_ns']);vis=[]
  for x in xs:
   if not vis or (x['header_ns']-vis[-1]['header_ns'])*1e-9>30:vis.append(x)
  if len(vis)>=2:cross.append({'method':m,'spatial_bin':list(key),'visits':len(vis),'first_header_ns':vis[0]['header_ns'],'last_header_ns':vis[-1]['header_ns'],'elapsed_s':(vis[-1]['header_ns']-vis[0]['header_ns'])*1e-9,'lateral_errors_m':[x['lateral_m'] for x in vis],'mean_signed_lateral_m':float(np.mean([x['lateral_m'] for x in vis])),'lap_repeat_range_m':float(np.ptp([x['lateral_m'] for x in vis]))})
 with (out/'cross_lap_spatial_bins.json').open('w') as f:json.dump({'method':'rounded 1m GT XY and 0.35rad GT-heading bins; repeated visits separated by >30 s','note':'approximate physical-location bins; not a full track lap segmentation; do not treat frames as independent','repeated_bins':cross},f,indent=2)
 print('outputs scored', {m:sum(r['method']==m for r in rows) for m in RUNS},'repeat_bins',len(cross),'arc range',float(s[-1]))
if __name__=='__main__':main()
