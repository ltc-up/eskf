#!/usr/bin/env python3
"""Core full-bag GT scoring for SIM-1 EKF/ESKF runs; no trajectory fit."""
import json, sys
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

BAG=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
RUN=Path(sys.argv[1]); OUT=RUN/'core_metrics.json'
R_NED_ENU=Rotation.from_matrix([[0,1,0],[1,0,0],[0,0,-1]])
R_NWU_ENU=Rotation.from_euler('z',90,degrees=True)
LEVER=np.array([1.5,0.,0.31])
def read(bag,topics,typer):
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=topics));out={t:[] for t in topics}
 while r.has_next():
  t,p,recv=r.read_next();m=deserialize_message(p,get_message(typer[t]));out[t].append(m)
 return out
def stamp(h):return h.stamp.sec+h.stamp.nanosec*1e-9
def qpose(m):
 q=m.pose.pose.orientation if hasattr(m.pose,'pose') else m.pose.orientation
 return [q.x,q.y,q.z,q.w]
def pos(m):
 p=m.pose.pose.position if hasattr(m.pose,'pose') else m.pose.position
 return [p.x,p.y,p.z]
def stats(v):
 v=np.asarray(v);v=v[np.isfinite(v)]
 return {k:float(np.percentile(v,p)) if len(v) else None for k,p in [('p50',50),('p95',95),('p99',99),('max',100)]}|{'count':int(len(v))}
# Use full original GT; transform NED position and the validated fixed quaternion convention to map/base_link.
g=read(BAG,['/flyeagle/ground_truth'],{'/flyeagle/ground_truth':'geometry_msgs/msg/PoseStamped'})['/flyeagle/ground_truth']
tg=np.array([stamp(m.header) for m in g]);pg=[];qg=[]
for m in g:
 p=m.pose.position;q=m.pose.orientation;rot=R_NWU_ENU*Rotation.from_quat([q.x,q.y,q.z,q.w]); por=R_NED_ENU.apply([p.x,p.y,p.z]);pg.append(por-rot.apply(LEVER));qg.append(rot.as_quat())
pg=np.asarray(pg);qg=np.asarray(qg);order=np.argsort(tg);tg=tg[order];pg=pg[order];qg=qg[order]
yaw=np.unwrap(Rotation.from_quat(qg).as_euler('xyz')[:,2]);speed=np.gradient(pg[:,0],tg)**2+np.gradient(pg[:,1],tg)**2;speed=np.sqrt(speed);curv=np.abs(np.gradient(yaw,tg)/np.maximum(speed,.5))
gt_gaps=np.diff(tg)
report={'run':str(RUN),'gt_samples':len(tg),'gt_gap_max_s':float(gt_gaps.max()),'gt_gaps_over_30ms':int(np.sum(gt_gaps>0.03)),'coordinate_transform':'GT position NED->ENU; GT quaternion fixed world rotation verified against TF; local_origin->base_link SE3 lever arm; no trajectory fit','bend_curvature_threshold_inv_m':0.005,'estimators':{}}
for name,topic in [('estimator','/localization/pose_twist_fusion_filter/kinematic_state')]:
 try:msgs=read(RUN/'output',[topic],{topic:'nav_msgs/msg/Odometry'})[topic]
 except Exception as e:
  print('read output error',e);raise
 te=np.array([stamp(m.header) for m in msgs]);pe=np.asarray([[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z] for m in msgs],dtype=float);qe=np.array([[m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w] for m in msgs])
 valid=(te>=tg[0])&(te<=tg[-1]);gt_i0=np.searchsorted(tg,te).clip(1,len(tg)-1);valid &= (tg[gt_i0]-tg[gt_i0-1])<=0.03;te=te[valid];pe=pe[valid];qe=qe[valid];gtp=np.column_stack([np.interp(te,tg,pg[:,j]) for j in range(3)]);gtr=Slerp(tg,Rotation.from_quat(qg))(te);er=Rotation.from_quat(qe);dp=pe-gtp;dxy=np.linalg.norm(dp[:,:2],axis=1);tangent=np.gradient(gtp[:,:2],axis=0);tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-9);lat=np.column_stack((-tangent[:,1],tangent[:,0]));along=np.sum(dp[:,:2]*tangent,axis=1);cross=np.sum(dp[:,:2]*lat,axis=1);rot_err=er*gtr.inv();rpy=rot_err.as_euler('xyz',degrees=True);yawerr=(rpy[:,2]+180)%360-180
 gt_i=np.searchsorted(tg,te).clip(1,len(tg)-1);gt_i-=np.abs(te-tg[gt_i-1])<np.abs(te-tg[gt_i]);cur=curv[gt_i];spd=speed[gt_i];masks={'all':np.ones(len(te),bool),'bend':cur>=0.005,'high_speed_ge_25mps':spd>=25,'high_speed_bend':(spd>=25)&(cur>=0.005)}
 metrics={'output_count':len(msgs),'valid_gt_pairs':len(te),'xy_rmse_m':float(np.sqrt(np.mean(dxy**2))),'longitudinal_rmse_m':float(np.sqrt(np.mean(along**2))),'lateral_rmse_m':float(np.sqrt(np.mean(cross**2))),'roll_rmse_deg':float(np.sqrt(np.mean(rpy[:,0]**2))),'pitch_rmse_deg':float(np.sqrt(np.mean(rpy[:,1]**2))),'yaw_rmse_deg':float(np.sqrt(np.mean(yawerr**2))),'coverage_fraction_vs_gt_time':float((te.max()-te.min())/(tg[-1]-tg[0])) if len(te)>1 else 0,'xyz_position_error_m':stats(np.linalg.norm(dp,axis=1)),'xy_position_error_m':stats(dxy),'longitudinal_error_m':stats(np.abs(along)),'lateral_error_m':stats(np.abs(cross)),'roll_error_deg':stats(np.abs(rpy[:,0])),'pitch_error_deg':stats(np.abs(rpy[:,1])),'yaw_error_deg':stats(np.abs(yawerr)),'segments':{}}
 for label,mask in masks.items():metrics['segments'][label]={'samples':int(mask.sum()),'duration_s':float(np.sum(np.diff(te)[mask[:-1]&mask[1:]&(np.diff(te)<0.03)])) if mask.sum()>1 else 0,'xy_m':stats(dxy[mask]),'longitudinal_m':stats(np.abs(along[mask])),'lateral_m':stats(np.abs(cross[mask])),'yaw_deg':stats(np.abs(yawerr[mask]))}
 report['estimators'][RUN.name]=metrics
OUT.write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2))
