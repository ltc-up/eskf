#!/usr/bin/env python3
"""Score every SIM-1 native NDT match at its scan Header and pair repeated positions."""
import csv,json,math
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp

BASE=Path('/media/ltc/新加卷/autoeagle'); OUT=BASE/'eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15'
RUN=BASE/'eskf_data/experiments/SIM-1/eskf_ndt_omp_full2'; REC=RUN/'output/output_0.mcap'
GT=BASE/'eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/sim0_ground_truth_map_base.csv'
MATCH='/localization/lidar_match'; SEED='/localization/eskf/seed_odom'; ESKF='/localization/pose_twist_fusion_filter/kinematic_state'
def stamp(h): return int(h.sec)*10**9+int(h.nanosec)
def readcsv(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rows):
 if rows:
  with p.open('w',newline='') as f:
   w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for x in rows for k in x)));w.writeheader();w.writerows(rows)
def readbag():
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(REC),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 types={x.name:x.type for x in r.get_all_topics_and_types()}; topics=[MATCH,SEED,ESKF]; cls={k:get_message(types[k]) for k in topics}; out={k:[] for k in topics};r.set_filter(rosbag2_py.StorageFilter(topics=topics))
 while r.has_next():
  topic,b,_=r.read_next();m=deserialize_message(b,cls[topic]);p=m.pose.pose.pose if topic==MATCH else m.pose.pose;pos=np.array([p.position.x,p.position.y,p.position.z]);q=np.array([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
  if topic==MATCH:out[topic].append((stamp(m.pose.header.stamp),int(m.observation_id),bool(m.matcher_valid),bool(m.converged),float(m.fitness) if m.fitness_available else math.nan,float(m.score) if m.score_available else math.nan,int(m.correspondences) if m.correspondences_available else -1,pos,q))
  else:out[topic].append((stamp(m.header.stamp),pos,q))
 return out,types
def main():
 OUT.mkdir(parents=True,exist_ok=True); g=readcsv(GT);gt=np.array([int(x['header_ns']) for x in g],np.int64);gp=np.array([[float(x[k]) for k in ('x','y','z')] for x in g]);gq=Rotation.from_quat([[float(x[k]) for k in ('qx','qy','qz','qw')] for x in g]);slerp=Slerp(gt.astype(float),gq)
 vel=np.gradient(gp,gt.astype(float)*1e-9,axis=0);speed=np.linalg.norm(vel[:,:2],axis=1); yaw=np.unwrap(gq.as_euler('xyz')[:,2]);yr=np.gradient(yaw,gt.astype(float)*1e-9);curv=np.divide(yr,speed,out=np.zeros_like(yr),where=speed>.5);arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(gp[:,:2],axis=0),axis=1))]
 data,types=readbag(); matches=sorted(data[MATCH]);seeds=sorted(data[SEED]);eskfs=sorted(data[ESKF]);st=np.array([x[0] for x in seeds],np.int64);sp=np.array([x[1] for x in seeds]);sq=Rotation.from_quat([x[2] for x in seeds]);et=np.array([x[0] for x in eskfs],np.int64);ep=np.array([x[1] for x in eskfs]);eq=Rotation.from_quat([x[2] for x in eskfs]);eslerp=Slerp(et.astype(float),eq)
 ev={int(x['observation_id']):x for x in readcsv(RUN/'events.csv') if x['source']=='LIDAR'}; rows=[]
 for m in matches:
  t,oid,valid,conv,fit,score,ncorr,p,q=m
  if not gt[0]<=t<=gt[-1]:continue
  i=np.clip(np.searchsorted(gt,t,side='right'),1,len(gt)-1);a=(t-gt[i-1])/(gt[i]-gt[i-1]);pg=gp[i-1]*(1-a)+gp[i]*a;qg=slerp([float(t)])[0];v=vel[i-1]*(1-a)+vel[i]*a;f=qg.apply([1.,0,0]);f[2]=0;f/=np.linalg.norm(f);lat=np.array([-f[1],f[0],0.]);d=p-pg;e=(qg.inv()*Rotation.from_quat(q)).as_euler('xyz',degrees=True)
  j=int(np.argmin(np.abs(st-t)));ds=sp[j]-pg;se=(qg.inv()*sq[j]).as_euler('xyz',degrees=True)
  if et[0]<=t<=et[-1]:
   k=np.clip(np.searchsorted(et,t,side='right'),1,len(et)-1);ea=(t-et[k-1])/(et[k]-et[k-1]);eskf_p=ep[k-1]*(1-ea)+ep[k]*ea;eskf_q=eslerp([float(t)])[0];ed=eskf_p-pg;ee=(qg.inv()*eskf_q).as_euler('xyz',degrees=True);eskf={'eskf_lateral_error_m':float(ed@lat),'eskf_longitudinal_error_m':float(ed@f),'eskf_xy_error_m':float(np.linalg.norm(ed[:2])),'eskf_yaw_error_deg':float(ee[2]),'eskf_same_header_available':True}
  else:eskf={'eskf_lateral_error_m':math.nan,'eskf_longitudinal_error_m':math.nan,'eskf_xy_error_m':math.nan,'eskf_yaw_error_deg':math.nan,'eskf_same_header_available':False}
  evr=ev.get(oid);pri={}
  if evr and int(evr['event_stamp_ns'])==t:
   inn=np.array([float(evr[f'innovation{k}']) for k in range(6)]);pp=p-inn[:3];pq=Rotation.from_quat(q)*Rotation.from_rotvec(-inn[3:]);pd=pp-pg;pe=(qg.inv()*pq).as_euler('xyz',degrees=True);pri={'prior_lateral_m':float(pd@lat),'prior_longitudinal_m':float(pd@f),'prior_xy_m':float(np.linalg.norm(pd[:2])),'prior_yaw_error_deg':float(pe[2]),'prior_event_join':True,'prior_event_id':int(evr['event_id'])}
  else:pri={'prior_lateral_m':math.nan,'prior_longitudinal_m':math.nan,'prior_xy_m':math.nan,'prior_yaw_error_deg':math.nan,'prior_event_join':False,'prior_event_id':None}
  rows.append({'observation_id':oid,'header_ns':t,'ndt_match_valid':valid,'converged':conv,'fitness':fit,'score':score,'correspondences':ncorr,'gt_x':float(pg[0]),'gt_y':float(pg[1]),'gt_yaw_rad':float(qg.as_euler('xyz')[2]),'ndt_lateral_error_m':float(d@lat),'ndt_longitudinal_error_m':float(d@f),'ndt_xy_error_m':float(np.linalg.norm(d[:2])),'ndt_yaw_error_deg':float(e[2]),'seed_nearest_header_ns':int(st[j]),'seed_minus_scan_ms':(int(st[j])-t)/1e6,'seed_lateral_error_m':float(ds@lat),'seed_longitudinal_error_m':float(ds@f),'seed_xy_error_m':float(np.linalg.norm(ds[:2])),'seed_yaw_error_deg':float(se[2]),'seed_nearest_within_10ms':abs(int(st[j])-t)<=10_000_000,'speed_mps':float(np.linalg.norm(v[:2])),'curvature_inv_m':float(curv[i-1]*(1-a)+curv[i]*a),'yaw_rate_rad_s':float(yr[i-1]*(1-a)+yr[i]*a),'gt_sideslip_beta_deg':float(np.degrees(math.atan2(qg.inv().apply(v)[1],qg.inv().apply(v)[0]))),'arc_s_m':float(arc[i-1]*(1-a)+arc[i]*a),**eskf,**pri})
 writecsv(OUT/'sim1_ndt_header_scored.csv',rows)
 # Recurrent positions are grouped coarsely, then checked against exact XY/heading tolerances.
 bins={}
 for r in rows:
  if not r['ndt_match_valid']:continue
  key=(math.floor(r['gt_x']/2.),math.floor(r['gt_y']/2.),round(r['gt_yaw_rad']/.6)); bins.setdefault(key,[]).append(r)
 rep=[]
 for key,xs in bins.items():
  xs.sort(key=lambda x:x['header_ns']);vis=[]
  for x in xs:
   if not vis or (int(x['header_ns'])-int(vis[-1]['header_ns']))>=50_000_000_000:vis.append(x)
  for a,b in zip(vis,vis[1:]):
   if math.hypot(a['gt_x']-b['gt_x'],a['gt_y']-b['gt_y'])>1.5 or abs((a['gt_yaw_rad']-b['gt_yaw_rad']+math.pi)%(2*math.pi)-math.pi)>.35:continue
   rep.append({'spatial_bin_x_m':key[0],'spatial_bin_y_m':key[1],'heading_bin':key[2],'visit_a_header_ns':a['header_ns'],'visit_b_header_ns':b['header_ns'],'lag_s':(int(b['header_ns'])-int(a['header_ns']))/1e9,'arc_a_m':a['arc_s_m'],'arc_b_m':b['arc_s_m'],'ndt_lateral_a_m':a['ndt_lateral_error_m'],'ndt_lateral_b_m':b['ndt_lateral_error_m'],'ndt_lateral_signed_delta_m':b['ndt_lateral_error_m']-a['ndt_lateral_error_m'],'ndt_sign_agreement':np.sign(a['ndt_lateral_error_m'])==np.sign(b['ndt_lateral_error_m']),'seed_lateral_a_m':a['seed_lateral_error_m'],'seed_lateral_b_m':b['seed_lateral_error_m'],'prior_lateral_a_m':a['prior_lateral_m'],'prior_lateral_b_m':b['prior_lateral_m'],'eskf_lateral_a_m':a['eskf_lateral_error_m'],'eskf_lateral_b_m':b['eskf_lateral_error_m'],'eskf_lateral_signed_delta_m':b['eskf_lateral_error_m']-a['eskf_lateral_error_m'],'speed_a_mps':a['speed_mps'],'speed_b_mps':b['speed_mps'],'yaw_rate_a_rad_s':a['yaw_rate_rad_s'],'yaw_rate_b_rad_s':b['yaw_rate_rad_s']})
 writecsv(OUT/'physical_track_repeatability.csv',rep)
 seed_dt=np.abs(np.array([float(x['seed_minus_scan_ms']) for x in rows]))
 summary={'source_topics':types,'message_counts':{k:len(v) for k,v in data.items()},'gt_rows':len(gt),'ndt_header_rows_scored':len(rows),'ndt_valid_rows':sum(x['ndt_match_valid'] for x in rows),'seed_nearest_within_10ms':sum(x['seed_nearest_within_10ms'] for x in rows),'seed_nearest_within_configured_120ms':int(np.sum(seed_dt<=120.)),'seed_offset_abs_p50_p95_max_ms':[float(x) for x in np.percentile(seed_dt,[50,95,100])],'prior_exact_event_id_and_header_joins':sum(x['prior_event_join'] for x in rows),'eskf_same_header_interpolation_rows':sum(x['eskf_same_header_available'] for x in rows),'repeated_spatial_visit_pairs':len(rep),'repeat_pair_lag_p50_s':float(np.median([x['lag_s'] for x in rep])) if rep else None,'repeat_pair_lag_p05_p95_s':[float(z) for z in np.percentile([x['lag_s'] for x in rep],[5,95])] if rep else None,'ndt_lateral_sign_agreement':float(np.mean([x['ndt_sign_agreement'] for x in rep])) if rep else None,'ndt_lateral_abs_repeat_delta_p50_cm':float(np.median(np.abs([x['ndt_lateral_signed_delta_m'] for x in rep]))*100) if rep else None,'route_identity_caveat':'coarse 2m XY and 0.6rad heading bins refined to <=1.5m XY and <=0.35rad heading, with >=50s separation; recurrence pairs are not a separately validated lap segmentation','seed_caveat':'SIM-1 ndt.yaml configures /localization/eskf/seed_odom as ekf_topic_name; NDT callback selects the nearest header state and enforces configured seed_max_age_s. This script reproduces nearest selection, retaining the exact offset.','prior_caveat':'prior reconstructed from exact observation_id and exact scan Header event raw innovation'}
 (OUT/'sim1_ndt_cross_lap_summary.json').write_text(json.dumps(summary,indent=2,allow_nan=False)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
