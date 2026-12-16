#!/usr/bin/env python3
"""Stream non-held-out raw SIM-0 LiDAR into a GT/TF aligned ROI map."""
import argparse,csv,json,struct
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp
from scipy.spatial import cKDTree
TOPICS=['/flyeagle/lidar_front/points','/flyeagle/lidar_left/points','/flyeagle/lidar_right/points']
def is_validation_time(sec, intervals):
 return any(float(lo) <= sec < float(hi) for lo,hi in intervals)
EX={'front':([2.123,0,.976],[180,-90,0]),'left':([1.56,.13,1.03],[-60,-90,0]),'right':([1.56,-.13,1.03],[60,-90,0])}
def main():
 a=argparse.ArgumentParser();a.add_argument('--bag',type=Path,required=True);a.add_argument('--gt',type=Path,required=True);a.add_argument('--reconstruction',type=Path,required=True);a.add_argument('--out',type=Path,required=True);a.add_argument('--holdout',nargs=2,type=float,default=[316.4,395.5]);a.add_argument('--build-interval',nargs=2,type=float,default=[237.3,316.4]);a.add_argument('--exclude-extra',nargs=2,type=float,action='append',default=[[5.5,7.0]]);a.add_argument('--corridor-centers-json',type=Path);x=a.parse_args();x.out.mkdir(parents=True,exist_ok=True)
 g=list(csv.DictReader(x.gt.open()));tt=np.array([int(r['header_ns']) for r in g],np.int64);basep=np.array([[float(r[k]) for k in ('x','y','z')] for r in g]);rr=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in g]);slerp=Slerp(tt.astype(float),rr);t0=int(tt[0])
 rec=json.loads(x.reconstruction.read_text());centers=[]
 if x.corridor_centers_json:
  centers=[np.asarray(q,dtype=float) for q in json.loads(x.corridor_centers_json.read_text())['centers_map_base_xyz']]
 else:
  for s in rec['sentinel_sources']:
   target=int(s['header_ns']);j=int(np.clip(np.searchsorted(tt,target),1,len(tt)-1));u=(target-tt[j-1])/(tt[j]-tt[j-1]);centers.append(basep[j-1]*(1-u)+basep[j]*u)
 # Use all preregistered physical sentinel centers, including the stationary
 # diagnostic outside the held-out recurrence.
 if not centers:
  raise RuntimeError('no validation centers inside held-out interval')
 # Also add all source labels from the held-out test interval stored by the
 # reconstruction pass (requested times map to this recurrence).
 xyz_centers=np.asarray(centers); center_tree=cKDTree(xyz_centers[:,:2]); raw_chunks=[]; msg_count={t:0 for t in TOPICS}; point_count=0; kept_points=0; outside=0
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(x.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={v.name:v.type for v in r.get_all_topics_and_types()};classes={t:get_message(types[t]) for t in TOPICS};r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
 while r.has_next():
  topic,b,_=r.read_next();m=deserialize_message(b,classes[topic]);h=m.header.stamp;ts=int(h.sec)*10**9+int(h.nanosec)
  if not tt[0]<=ts<=tt[-1]:continue
  sec=(ts-t0)*1e-9
  if not (x.build_interval[0] <= sec < x.build_interval[1]):continue
  if is_validation_time(sec,[x.holdout,*x.exclude_extra]):outside+=1;continue
  j=int(np.clip(np.searchsorted(tt,ts),1,len(tt)-1));u=(ts-tt[j-1])/(tt[j]-tt[j-1]);posep=basep[j-1]*(1-u)+basep[j]*u;poser=slerp([float(ts)])[0]
  center_distance,center_id=center_tree.query(posep[:2],k=1)
  if center_distance>250.:continue
  center=xyz_centers[int(center_id)]
  f={z.name:z for z in m.fields};dtype=np.dtype({'names':['x','y','z','i'],'formats':['<f4','<f4','<f4','<f4'],'offsets':[f[k].offset for k in ['x','y','z','intensity']],'itemsize':m.point_step});raw=np.frombuffer(m.data,dtype=dtype,count=m.width*m.height);p=np.column_stack([raw[k].astype(np.float32,copy=False) for k in ['x','y','z','i']]);point_count+=len(p)
  sensor=topic.rsplit('_',1)[1].split('/')[0] if False else ('front' if 'front' in topic else 'left' if 'left' in topic else 'right');tr,eul=EX[sensor];rot=Rotation.from_euler('xyz',eul,degrees=True);bxyz=rot.apply(p[:,:3])+tr;world=poser.apply(bxyz)+posep
  mask=np.zeros(len(world),dtype=bool)
  in_xy=(world[:,0]-center[0])**2+(world[:,1]-center[1])**2<=120.**2
  in_z=(world[:,2]>=center[2]-10.)&(world[:,2]<=center[2]+30.)
  mask=in_xy & in_z
  w=world[mask];inten=p[mask,3];kept_points+=len(w)
  if len(w): raw_chunks.append(np.column_stack([w,inten]).astype(np.float32,copy=False))
  if sum(msg_count.values())%100==0:print(f"processed={sum(msg_count.values())} raw_map_points={kept_points}",flush=True)
  msg_count[topic]+=1
 rawpoints=np.concatenate(raw_chunks,axis=0) if raw_chunks else np.empty((0,4),np.float32)
 pcd=x.out/'mapB_nonholdout_raw.pcd';header=(f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(rawpoints)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(rawpoints)}\nDATA binary\n').encode();
 with pcd.open('wb') as f:f.write(header);f.write(rawpoints.tobytes())
 summary={'build_interval_s':x.build_interval,'holdout_elapsed_s':x.holdout,'additional_validation_exclusions_s':x.exclude_extra,'corridor_centers_count':len(centers),'corridor_centers_json':str(x.corridor_centers_json) if x.corridor_centers_json else None,'raw_messages_skipped_in_all_validation_exclusions':outside,'nonholdout_messages_used_by_topic':msg_count,'raw_points_examined':point_count,'points_within_target_ROIs_before_voxel':kept_points,'mapB_raw_points':len(rawpoints),'mapB_path':str(pcd),'mapB_is_raw':True,'downsampling':'Map-B raw point cloud is passed through the same PCL VoxelGrid leaf_size=0.8m implementation as Map-A in prepare_maps.cpp','GT_transform':'input CSV is already map/base_link under the audited SIM-1 contract; no second basis or lever transform applied','sensor_extrinsics':EX,'deskew':'none; PointCloud2 has no per-point time','caveat':'Map-B is a same-run GT/TF accumulated map from non-held-out passes, not independent physical truth.'};(x.out/'mapb_stream_manifest.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
