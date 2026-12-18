#!/usr/bin/env python3
"""Re-score archived SIM-1 full runs by GT-defined independent speed/curvature masks.
Uses the existing SIM-1 coordinate contract, no time offset or trajectory fit.
"""
import csv,json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from scipy.spatial.transform import Rotation,Slerp
from scipy.interpolate import interp1d
import sys
sys.path.insert(0,str(Path(__file__).parent))
import e1_geometry
ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm4_frontend_system_2026-12-11')
TOPIC='/localization/pose_twist_fusion_filter/kinematic_state'
def read_odom(path):
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=[TOPIC]))
 t=[];p=[];q=[]
 while r.has_next():
  topic,b,_=r.read_next();m=deserialize_message(b,Odometry);t.append(m.header.stamp.sec+m.header.stamp.nanosec*1e-9);a=m.pose.pose.position;u=m.pose.pose.orientation;p.append([a.x,a.y,a.z]);q.append([u.x,u.y,u.z,u.w])
 return np.array(t),np.array(p),np.array(q)
def summary(x):
 x=np.asarray(x);return {'n':len(x),'rmse':float(np.sqrt(np.mean(x*x))) if len(x) else None,'p50':float(np.percentile(np.abs(x),50)) if len(x) else None,'p95':float(np.percentile(np.abs(x),95)) if len(x) else None,'p99':float(np.percentile(np.abs(x),99)) if len(x) else None,'max':float(np.max(np.abs(x))) if len(x) else None}
def main():
 tg,pg,qg,sg,cg=e1_geometry.gt();res={}
 for name in ['ekf_ndt_omp_full2','eskf_ndt_omp_full2']:
  te,pe,qe=read_odom(ROOT/name/'output');order=np.argsort(te);te=te[order];pe=pe[order];qe=qe[order]
  i=np.searchsorted(tg,te).clip(1,len(tg)-1);valid=(te>=tg[0])&(te<=tg[-1])&((tg[i]-tg[i-1])<=.03);te=te[valid];pe=pe[valid];qe=qe[valid];i=i[valid]
  gp=np.column_stack([np.interp(te,tg,pg[:,j]) for j in range(3)]);gr=Slerp(tg,Rotation.from_quat(qg))(te);d=pe-gp;vel=np.column_stack([np.interp(te,tg,np.gradient(pg[:,j],tg)) for j in range(2)]);vel/=np.maximum(np.linalg.norm(vel,axis=1)[:,None],1e-9);lat=np.column_stack([-vel[:,1],vel[:,0]]);long=np.sum(d[:,:2]*vel,axis=1);cross=np.sum(d[:,:2]*lat,axis=1);yaw=(Rotation.from_quat(qe)*gr.inv()).as_euler('xyz',degrees=True)[:,2];spd=np.interp(te,tg,sg);cur=np.interp(te,tg,cg)
  masks={'all':np.ones(len(te),bool),'high_speed_bend':(spd>=25)&(cur>=.005),'high_speed_straight':(spd>=25)&(cur<.005),'moving_straight':(spd>=5)&(cur<.005),'ordinary_bend':(spd>=5)&(spd<25)&(cur>=.005)}
  segments={}
  for label,m in masks.items():segments[label]={'samples':int(m.sum()),'xy_m':summary(np.linalg.norm(d[m,:2],axis=1)),'lateral_m':summary(cross[m]),'longitudinal_m':summary(long[m]),'yaw_deg':summary(yaw[m])}
  dt=np.diff(te);res[name]={'samples':len(te),'coverage_fraction_vs_gt_time':float((te.max()-te.min())/(tg[-1]-tg[0])),'output_interval_ms':{q:float(np.percentile(dt*1000,v)) for q,v in [('p50',50),('p95',95),('p99',99),('max',100)]},'gaps_gt_20ms':int(np.sum(dt>.02)),'gaps_gt_50ms':int(np.sum(dt>.05)),'segments':segments}
  print(name,'samples',len(te),'high_speed_bend_lateral_p95',segments['high_speed_bend']['lateral_m']['p95'],'high_speed_straight_lateral_p95',segments['high_speed_straight']['lateral_m']['p95'],flush=True)
 OUT.mkdir(exist_ok=True,parents=True);(OUT/'full_system_segments.json').write_text(json.dumps(res,indent=2))
if __name__=='__main__':main()
