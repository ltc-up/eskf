#!/usr/bin/env python3
"""M-A/M-B paired kinematic sensitivity from archived common ESKF/Header sensor streams."""
import csv,json
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp
BASE=Path('/media/ltc/新加卷/autoeagle');ARCH=BASE/'eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15';MCAP=BASE/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output/output_0.mcap';GT=BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
ODOM='/localization/pose_twist_fusion_filter/kinematic_state';TWIST='/localization/twist_estimator/twist_from_ins';ANCHORS=[49.0,85.8,118.6,145.3,197.7];HORIZONS=[.1,.5,1.,2.,5.,10.]
# From auto-eagle-main fast_lio/config/a2rl_race.urdf.xacro: base_link->front_wheel x=1.606m, front_wheel->kistler x=-0.049m, aligned axes. The kistlerCallback lever correction is v_base = v_sensor - omega x r_sensor.
KISTLER_R_BASE_M=np.array([1.557,0.0,0.0])
def readcsv(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def main():
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(MCAP),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={x.name:x.type for x in r.get_all_topics_and_types()};oc=get_message(types[ODOM]);tc=get_message(types[TWIST]);states=[];inputs=[]
 while r.has_next():
  topic,data,_=r.read_next()
  if topic==ODOM:
   m=deserialize_message(data,oc);h=m.header.stamp;st=h.sec*10**9+h.nanosec;p=m.pose.pose.position;q=m.pose.pose.orientation;tw=m.twist.twist;states.append((st,np.array([p.x,p.y,p.z]),Rotation.from_quat([q.x,q.y,q.z,q.w]),np.array([tw.linear.x,tw.linear.y,tw.angular.z])))
  elif topic==TWIST:
   m=deserialize_message(data,tc);h=m.header.stamp;st=h.sec*10**9+h.nanosec;v=m.twist.twist;inputs.append((st,v.linear.x,v.linear.y,v.angular.z))
 if len(states)<10000 or len(inputs)<10000:raise ValueError(f'insufficient stream data: states {len(states)}, twists {len(inputs)}')
 states.sort(key=lambda x:x[0]);inputs.sort(key=lambda x:x[0]);sn=np.array([x[0] for x in states],np.int64);sp=np.array([x[1] for x in states]);sq=Rotation.from_quat([x[2].as_quat() for x in states]);snv=np.array([x[3] for x in states]);it=np.array([x[0] for x in inputs],np.int64);iv=np.array([[x[1],x[2],x[3]] for x in inputs])
 g=readcsv(GT);gn=np.array([int(x['header_ns']) for x in g],np.int64);gp=np.array([[float(x[k]) for k in ('x','y','z')] for x in g]);gq=Rotation.from_quat([[float(x[k]) for k in ('qx','qy','qz','qw')] for x in g]);gsl=Slerp(gn.astype(float),gq);gv=np.gradient(gp,gn*1e-9,axis=0);gyaw=np.unwrap(gq.as_euler('xyz')[:,2]);gwr=np.gradient(gyaw,gn*1e-9);gspeed=np.linalg.norm(gv[:,:2],axis=1)
 start_ns=int(gn[0]);out=[]
 for sec in ANCHORS:
  anchor=start_ns+round(sec*1e9);si=int(np.argmin(np.abs(sn-anchor)));t0=int(sn[si]);p0=sp[si].copy();R0=sq[si];yaw0=R0.as_euler('xyz')[2]
  for horizon in HORIZONS:
   tend=t0+round(horizon*1e9)
   if tend>min(it[-1],gn[-1]):continue
   mask=(it>=t0)&(it<=tend);tt=it[mask].astype(float)*1e-9;u=iv[mask]
   # Need endpoint samples and interpolation at t0/tend for a fair common interval.
   query=np.r_[t0,tend].astype(float)*1e-9;u0=np.array([np.interp(query, it.astype(float)*1e-9,iv[:,k]) for k in range(3)]).T
   ts=np.r_[t0, it[(it>t0)&(it<tend)],tend].astype(float)*1e-9;uu=np.column_stack([np.interp(ts,it.astype(float)*1e-9,iv[:,k]) for k in range(3)])
   # Base-link linear velocity at sensor point corrected with the archived installation lever arm. For planar z-rate and x-only arm this changes vy by -wz*r_x.
   uu[:,1]=uu[:,1]-uu[:,2]*KISTLER_R_BASE_M[0]
   pa=p0.copy();pb=p0.copy();ya=yaw0;used_yaw=0.
   for j in range(len(ts)-1):
    dt=ts[j+1]-ts[j];w=.5*(uu[j,2]+uu[j+1,2]);ym=ya+.5*w*dt;vx=.5*(uu[j,0]+uu[j+1,0]);vy=.5*(uu[j,1]+uu[j+1,1]);pa[:2]+=vx*np.array([np.cos(ym),np.sin(ym)])*dt;pb[:2]+=np.array([[np.cos(ym),-np.sin(ym)],[np.sin(ym),np.cos(ym)]])@np.array([vx,vy])*dt;ya+=w*dt;used_yaw+=w*dt
   j=int(np.searchsorted(gn,tend,side='right'));j=max(1,min(j,len(gn)-1));a=(tend-gn[j-1])/(gn[j]-gn[j-1]);pg=gp[j-1]*(1-a)+gp[j]*a;qg=gsl(float(tend));vgt=gv[j-1]*(1-a)+gv[j]*a;beta=np.degrees(np.arctan2(qg.inv().apply(vgt)[1],qg.inv().apply(vgt)[0]));ygt=float(gyaw[j-1]*(1-a)+gyaw[j]*a);stateidx=int(np.clip(np.searchsorted(sn,tend),1,len(sn)-1));statep=sp[stateidx];stateR=sq[stateidx]
   for model,pm in [('M-A_vx_yaw',pa),('M-B_vx_vy_yaw',pb)]:
    f=qg.apply([1.,0.,0.]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0]);d=pm-pg;yerr=np.degrees(np.arctan2(np.sin(ya-ygt),np.cos(ya-ygt)))
    out.append({'anchor_s':sec,'anchor_header_ns':t0,'horizon_s':horizon,'model':model,'common_init_source':'E1-agnostic SIM1 ESKF MCAP kinematic_state at nearest Header','common_initial_position_xyz':p0.tolist(),'common_initial_yaw_rad':float(yaw0),'common_yaw_input':'published converter twist_from_ins angular.z; shared by M-A/M-B','vx_input':'published converter twist_from_ins linear.x; identical both arms','vy_input':'published converter twist_from_ins linear.y corrected to base_link using URDF lever arm [1.557,0,0]m and same wz; M-A omits, M-B integrates','pred_x':float(pm[0]),'pred_y':float(pm[1]),'gt_x':float(pg[0]),'gt_y':float(pg[1]),'lateral_error_m':float(d@lat),'longitudinal_error_m':float(d@f),'xy_error_m':float(np.linalg.norm(d[:2])),'yaw_error_deg':float(yerr),'gt_sideslip_beta_deg':float(beta),'kistler_vy_mean_mps_base_corrected':float(np.mean(uu[:,1])),'kistler_vy_sensor_mean_mps':float(np.mean(np.interp(ts,it.astype(float)*1e-9,iv[:,1]))),'shared_integrated_yaw_delta_rad':float(used_yaw),'native_eskf_endpoint_xy_error_m':float(np.linalg.norm(statep[:2]-pg[:2])),'native_eskf_endpoint_yaw_error_deg':float(np.degrees((gsl(float(tend)).inv()*stateR).as_rotvec()[2])),'scope':'paired open-loop planar integration only; not full production EKF or native ESKF replay; Kistler vy lever-arm corrected using production URDF geometry'})
 outdir=ARCH/'motion';outdir.mkdir(parents=True,exist_ok=True)
 with (outdir/'motion_prediction.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(out[0]));w.writeheader();w.writerows(out)
 print('M-A/M-B rows',len(out),'anchors',ANCHORS,'horizons',HORIZONS)
if __name__=='__main__':main()
