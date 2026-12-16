#!/usr/bin/env python3
"""Build a GT/TF accumulated held-out SIM-0 map without synthetic deskew.

Also reconstruct selected three-LiDAR base_link scans for NDT Map-A/B pairing.
This is an offline research tool; map build and validation intervals are explicit.
"""
from __future__ import annotations
import argparse, csv, json, struct
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation, Slerp

TOPICS=["/flyeagle/lidar_front/points","/flyeagle/lidar_left/points","/flyeagle/lidar_right/points"]
EXTRINSICS={
 "front":([2.123,0,0.976],[180,-90,0]),
 "left":([1.56,0.13,1.03],[-60,-90,0]),
 "right":([1.56,-0.13,1.03],[60,-90,0]),
}

def read_gt(path):
 with path.open(newline='') as stream:
  rows=list(csv.DictReader(stream))
 t=np.asarray([int(r['header_ns']) for r in rows],np.int64)
 p=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rows])
 q=np.asarray([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
 # This archived CSV is already in map/base_link coordinates.  Its lineage is
 # the fixed raw-GT->map/base conversion audited in SIM1_COORDINATE_CONTRACT.md;
 # applying that conversion again silently moves the trajectory by hundreds
 # of metres and invalidates Map-B.
 return t,p,Rotation.from_quat(q)

def point_array(m):
 fields={f.name:f for f in m.fields}
 needed=('x','y','z','intensity')
 if not all(k in fields for k in needed): raise ValueError('PointCloud2 lacks xyz/intensity')
 dtypes={7:np.dtype('<f4'),8:np.dtype('<f8')}
 descr=[]
 for k in needed:
  f=fields[k]; descr.append((k,dtypes[f.datatype],f.offset))
 dtype=np.dtype({'names':[x[0] for x in descr], 'formats':[x[1] for x in descr],
                 'offsets':[x[2] for x in descr], 'itemsize':m.point_step})
 a=np.frombuffer(m.data,dtype=dtype,count=m.width*m.height)
 return np.column_stack([a[k].astype(np.float32,copy=False) for k in needed])

def compose_xyz(a, name, pose_p, pose_r):
 tr, eul=EXTRINSICS[name]
 rbl=Rotation.from_euler('xyz',eul,degrees=True)
 xyz=rbl.apply(a[:,:3])+np.asarray(tr)
 xyz=pose_r.apply(xyz)+pose_p
 return np.column_stack([xyz,a[:,3]]).astype(np.float32,copy=False)

def pcd_header(n, frame):
 return (f"# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\n"
 f"SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\n"
 f"VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n").encode()

def main():
 ap=argparse.ArgumentParser(); ap.add_argument('--bag',type=Path,required=True);ap.add_argument('--gt',type=Path,required=True)
 ap.add_argument('--out',type=Path,required=True);ap.add_argument('--build-seconds',nargs=2,type=float,default=[395.5,472.0])
 ap.add_argument('--test-seconds',nargs=2,type=float,default=[316.4,395.5]);ap.add_argument('--sentinels',nargs='*',type=float,default=[6.185,85.8,107.,118.6,145.3,197.7]);ap.add_argument('--save-heldout-sources',action='store_true')
 a=ap.parse_args(); a.out.mkdir(parents=True,exist_ok=True)
 gt_t,gt_p,gt_r=read_gt(a.gt); t0=int(gt_t[0]); interp=Slerp(gt_t.astype(float),gt_r)
 reader=rosbag2_py.SequentialReader(); reader.open(rosbag2_py.StorageOptions(uri=str(a.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 types={x.name:x.type for x in reader.get_all_topics_and_types()}; classes={k:get_message(types[k]) for k in TOPICS}; reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))
 period=79.096
 requests=[('stationary',a.sentinels[0])]
 for target in a.sentinels[1:]:
  shifted=target
  while shifted < a.test_seconds[0]: shifted += period
  if shifted < a.test_seconds[1]: requests.append((f'{target:g}s',shifted))
 # Test scenes are chosen in the held-out interval. Build data may come from
 # any other recorded passes, but only if the vehicle was near one of these
 # preselected physical regions; no held-out timestamps enter Map-B.
 centers=[]
 for _,sec in requests:
  ts=t0+int(sec*1e9); j=int(np.clip(np.searchsorted(gt_t,ts),1,len(gt_t)-1));u=(ts-gt_t[j-1])/(gt_t[j]-gt_t[j-1]);centers.append(gt_p[j-1]*(1-u)+gt_p[j]*u)
 keep_ranges=[(a.test_seconds[0],a.test_seconds[1])]
 clouds={k:{} for k in TOPICS}; counts={k:0 for k in TOPICS}
 while reader.has_next():
  topic,buf,rec=reader.read_next(); m=deserialize_message(buf,classes[topic]); h=m.header.stamp; ts=int(h.sec)*10**9+int(h.nanosec)
  if not (gt_t[0]<=ts<=gt_t[-1]): continue
  rel=(ts-t0)*1e-9
  is_test=a.test_seconds[0] <= rel < a.test_seconds[1]
  if not is_test:
   j=int(np.clip(np.searchsorted(gt_t,ts),1,len(gt_t)-1));u=(ts-gt_t[j-1])/(gt_t[j]-gt_t[j-1]);pnow=gt_p[j-1]*(1-u)+gt_p[j]*u
   if not any(np.linalg.norm((pnow-c)[:2])<=250. for c in centers): continue
  clouds[topic][ts]=point_array(m); counts[topic]+=1
 # Match the audited 10ms approximate synchronizer, requiring one-to-one sensor messages.
 front=clouds[TOPICS[0]]; left=clouds[TOPICS[1]]; right=clouds[TOPICS[2]]
 def nearest(d,t):
  ks=np.fromiter(d.keys(),dtype=np.int64); i=int(np.argmin(np.abs(ks-t))); return int(ks[i]) if abs(int(ks[i])-t)<=10_000_000 else None
 build=[]; tuples=[]; picked={}
 for tf in sorted(front):
  tl=nearest(left,tf); tr=nearest(right,tf)
  if tl is None or tr is None: continue
  # Fusion input is front-header time and front,left,right concatenation order.
  j=int(np.clip(np.searchsorted(gt_t,tf),1,len(gt_t)-1)); u=(tf-gt_t[j-1])/(gt_t[j]-gt_t[j-1])
  pos=gt_p[j-1]*(1-u)+gt_p[j]*u; rot=interp([float(tf)])[0]
  rel=(tf-t0)*1e-9
  names=('front','left','right'); arrays=(front[tf],left[tl],right[tr])
  base=np.concatenate([np.column_stack([Rotation.from_euler('xyz',EXTRINSICS[n][1],degrees=True).apply(x[:,:3])+EXTRINSICS[n][0],x[:,3]]) for n,x in zip(names,arrays)]).astype(np.float32)
  if a.test_seconds[0] <= rel < a.test_seconds[1] or 5.5 <= rel < 7.0:
   tuples.append({'header_ns':tf,'elapsed_s':rel,'front_ns':tf,'left_ns':tl,'right_ns':tr,'points':int(len(base))})
   picked[tf]=base
  if not (a.test_seconds[0] <= rel < a.test_seconds[1]):
   world=base.copy()
   world[:,:3]=rot.apply(base[:,:3])+pos
   build.append(world)
 if not build: raise RuntimeError('no build scans matched the preregistered interval')
 allb=np.concatenate(build); del build
 rawpath=a.out/'mapb_build_raw.pcd'; n=len(allb)
 with rawpath.open('wb') as f: f.write(pcd_header(n,'map')); f.write(allb.tobytes(order='C'))
 # Save source snapshots nearest to preregistered held-out recurrence targets.
 records=[]
 for label,target in requests:
  if not picked: continue
  ts=min(picked,key=lambda x:abs((x-t0)*1e-9-target)); b=picked[ts]; rel=(ts-t0)*1e-9
  sp=a.out/f'source_{label}_{target:.3f}s_{ts}.pcd'
  with sp.open('wb') as f:f.write(pcd_header(len(b),'base_link'));f.write(b.tobytes(order='C'))
  records.append({'label':label,'requested_elapsed_s':target,'actual_elapsed_s':rel,'header_ns':ts,'source_pcd':str(sp),'raw_base_points':len(b)})
 heldout_records=[]
 if a.save_heldout_sources:
  held_dir=a.out/'heldout_sources';held_dir.mkdir(parents=True,exist_ok=True)
  for ts,b in sorted(picked.items()):
   rel=(ts-t0)*1e-9
   if not (a.test_seconds[0] <= rel < a.test_seconds[1]): continue
   sp=held_dir/f'{ts}.pcd'
   with sp.open('wb') as f:f.write(pcd_header(len(b),'base_link'));f.write(b.tobytes(order='C'))
   heldout_records.append({'header_ns':ts,'elapsed_s':rel,'source_pcd':str(sp),'raw_base_points':len(b)})
  with (a.out/'heldout_sources.csv').open('w',newline='') as f:
   if heldout_records:
    w=csv.DictWriter(f,fieldnames=list(heldout_records[0]));w.writeheader();w.writerows(heldout_records)
 summary={'build_rule':'all acquisition passes outside held-out Header interval, limited to 250m around preregistered test-scene centers','validation_interval_s':a.test_seconds,'gt_first_header_ns':t0,'gt_last_header_ns':int(gt_t[-1]),'raw_cloud_message_counts_retained_for_relevant_intervals':counts,'matched_validation_triplets':len(tuples),'validation_triplet_examples':tuples[:3],'mapb_raw_point_count':n,'mapb_raw_pcd':str(rawpath),'sentinel_sources':records,'heldout_source_count':len(heldout_records),'heldout_source_index':str(a.out/'heldout_sources.csv') if heldout_records else None,'extrinsics':EXTRINSICS,'deskew':'disabled; pointwise acquisition times unavailable','caveat':'Map-B uses non-held-out passes with same-run Header GT/TF. It is not an independent physical oracle.'}
 (a.out/'reconstruction_manifest.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
