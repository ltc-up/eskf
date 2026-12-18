#!/usr/bin/env python3
"""NM4 bounded relative-motion test on adjacent frozen E1 source scans.
Kistler/Bosch raw Header integration and 2D scan ICP share only an initial guess;
GT and map poses are read after both relative estimates are computed.
"""
import csv,json,sys,time
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).parent))
import udf_t8_cached as old
ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10');CAP=ROOT/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv';GT=ROOT/'analysis/gt_pairs.csv';BAG=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag');OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm4_frontend_system_2026-12-11');W=(1,2,4,6)
def readcsv(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def win(e):
 e=int(e);return (e-1)//10 if e<=50 else (5 if e<=59 else 6)
def get_sensor():
 from eav25_bsu_msgs.msg import Kistler,KistlerStatus
 types={'/sensor/kistler/measurement':Kistler,'/sensor/kistler/status':KistlerStatus,'/sensor/bosch/imu':Imu};r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(BAG),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
 raw={k:[] for k in types}
 while r.has_next():
  topic,b,_=r.read_next();m=deserialize_message(b,types[topic]);t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
  if topic.endswith('measurement'):raw[topic].append([t,m.velocity_raw.x,m.velocity_raw.y])
  elif topic.endswith('status'):raw[topic].append([t,m.stst])
  else:raw[topic].append([t,m.angular_velocity.z])
 return {k:np.array(v) for k,v in raw.items()}
def wrap(a):return (a+np.pi)%(2*np.pi)-np.pi
def integrate(a,b,k,imu):
 tt=np.arange(a,b,.005);tt=np.r_[tt,b];dt=np.diff(tt);mid=(tt[:-1]+tt[1:])*.5
 vx=np.interp(mid,k[:,0],k[:,1]);vy=np.interp(mid,k[:,0],k[:,2]);w=np.interp(mid,imu[:,0],imu[:,1]);# Sensor-to-base lever arm, SIM-1 config r=(3.157,0,.497)m.
 vy=vy-3.157*w
 p=np.zeros(2);yaw=0.
 for h,x,y,z in zip(dt,vx,vy,w):
  th=yaw+.5*z*h;c=np.cos(th);s=np.sin(th);p+=h*np.array([c*x-s*y,s*x+c*y]);yaw+=z*h
 return p,wrap(yaw)
def icp(src,target,p0,yaw0):
 tree=cKDTree(target);p=p0.copy();yaw=float(yaw0);history=[]
 for it in range(25):
  c=np.cos(yaw);s=np.sin(yaw);R=np.array([[c,-s],[s,c]]);x=src.copy();x[:,:2]=src[:,:2]@R.T+p
  d,ix=tree.query(x,k=1,workers=1);mask=d<2.0
  if mask.sum()<80:return p,yaw,False,it,history
  inds=np.flatnonzero(mask);inds=inds[np.argsort(d[inds])[:max(80,int(.7*len(inds)))]];a=x[inds,:2];b=target[ix[inds],:2];ca=a.mean(0);cb=b.mean(0);u,_,vt=np.linalg.svd((a-ca).T@(b-cb));Q=vt.T@u.T
  if np.linalg.det(Q)<0:vt[-1]*=-1;Q=vt.T@u.T
  theta=np.arctan2(Q[1,0],Q[0,0]);shift=cb-Q@ca;p=Q@p+shift;yaw=wrap(yaw+theta);history.append(float(np.median(d[inds])))
  if np.linalg.norm(shift)<1e-4 and abs(theta)<1e-5:return p,yaw,True,it+1,history
 return p,yaw,False,25,history
def pose(r,prefix):
 p=np.array([float(r[prefix+'_'+x]) for x in 'xyz']);q=Rotation.from_quat([float(r[prefix+'_q'+x]) for x in 'xyzw']);return p,q
def relative(a,b):
 pa,qa=a;pb,qb=b;d=qa.inv().apply(pb-pa)[:2];dy=(qa.inv()*qb).as_euler('xyz')[2];return d,wrap(dy)
def main():
 cap=readcsv(CAP);sensor=get_sensor();k=sensor['/sensor/kistler/measurement'];imu=sensor['/sensor/bosch/imu'];status=sensor['/sensor/kistler/status'];assert len(k)>100 and len(imu)>100
 gt={int(x['header_ns']):x for x in readcsv(GT)};rows=[];indices=[i for i in range(len(cap)-1) if win(cap[i]['event_id']) in W and win(cap[i]['event_id'])==win(cap[i+1]['event_id']) and (int(cap[i+1]['header_ns'])-int(cap[i]['header_ns']))<150_000_000]
 for i in indices:
  a,b=cap[i:i+2];ta=int(a['header_ns'])*1e-9;tb=int(b['header_ns'])*1e-9
  km=k[(k[:,0]>=ta-.02)&(k[:,0]<=tb+.02)];im=imu[(imu[:,0]>=ta-.02)&(imu[:,0]<=tb+.02)];st=status[(status[:,0]>=ta-.02)&(status[:,0]<=tb+.02)]
  if len(km)<2 or len(im)<2 or len(st)<2 or np.any(st[:,1]!=0):continue
  pred_p,pred_y=integrate(ta,tb,k,imu);src=old.impl.read_pcd_xyz(b['source_file']);target=old.impl.read_pcd_xyz(a['source_file']);start=time.perf_counter();icp_p,icp_y,ok,nit,hist=icp(src,target,pred_p,pred_y);wall=(time.perf_counter()-start)*1000
  rows.append({'window':win(a['event_id']),'frame_a':int(a['physical_frame_id']),'frame_b':int(b['physical_frame_id']),'header_a_ns':int(a['header_ns']),'header_b_ns':int(b['header_ns']),'dt_s':tb-ta,'kistler_samples':len(km),'imu_samples':len(im),'status_samples':len(st),'prediction_xy':pred_p.tolist(),'prediction_yaw_rad':pred_y,'icp_xy':icp_p.tolist(),'icp_yaw_rad':icp_y,'icp_success':ok,'icp_iter':nit,'icp_median_nn_history':hist,'icp_wall_ms':wall})
  print('PAIR',i,'window',win(a['event_id']),'icp',ok,nit,round(wall,1),flush=True)
 # Only now evaluate against GT and NDT scan-to-map relative poses.
 bycap={int(x['physical_frame_id']):x for x in cap}
 for r in rows:
  a=bycap[r['frame_a']];b=bycap[r['frame_b']];ga=gt[int(a['header_ns'])];gb=gt[int(b['header_ns'])];gpose=lambda g:(np.array([float(g['gt_'+x]) for x in 'xyz']),Rotation.from_quat([float(g['gt_q'+x]) for x in 'xyzw']))
  gxy,gy=relative(gpose(ga),gpose(gb));mxy,my=relative(pose(a,'match'),pose(b,'match'));r['gt_xy']=gxy.tolist();r['gt_yaw_rad']=gy;r['map_relative_xy']=mxy.tolist();r['map_relative_yaw_rad']=my
  for key,xy,yaw in [('prediction',r['prediction_xy'],r['prediction_yaw_rad']),('icp',r['icp_xy'],r['icp_yaw_rad']),('map_relative',mxy,my)]:r[key+'_translation_error_m']=float(np.linalg.norm(np.array(xy)-gxy));r[key+'_yaw_error_deg']=float(np.degrees(abs(wrap(yaw-gy))))
 summary={}
 for w in W:
  z=[r for r in rows if r['window']==w];good=[r for r in z if r['icp_success']];summary[str(w)]={'pairs':len(z),'icp_success':len(good),'dt_s_median':float(np.median([r['dt_s'] for r in z])),'icp_wall_ms_p50_p95':[float(np.percentile([r['icp_wall_ms'] for r in z],q)) for q in [50,95]]}
  for name in ['prediction','icp','map_relative']:
   summary[str(w)][name]={field+'_median':float(np.median([r[name+'_'+field] for r in z])) for field in ['translation_error_m','yaw_error_deg']}
   if good:summary[str(w)][name]['success_subset_translation_median']=float(np.median([r[name+'_translation_error_m'] for r in good]))
 OUT.mkdir(exist_ok=True,parents=True);(OUT/'relative_motion.json').write_text(json.dumps({'method':'raw Kistler velocity and Bosch yaw integration, 2D trimmed point-to-point ICP on adjacent frozen Source, same Header GT; scan-to-map relative is diagnostic','sensor_samples':{k:len(v) for k,v in sensor.items()},'rows':rows,'summary':summary},indent=2));print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
