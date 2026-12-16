#!/usr/bin/env python3
"""Reconstruct a short SIM-0 static three-LiDAR sequence, with GT only as an offline seed."""
import argparse,csv
from pathlib import Path
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp

TOPICS=['/flyeagle/lidar_front/points','/flyeagle/lidar_left/points','/flyeagle/lidar_right/points']
EX={'front':([2.123,0,.976],[180,-90,0]),'left':([1.56,.13,1.03],[-60,-90,0]),'right':([1.56,-.13,1.03],[60,-90,0])}
def stamp(h): return int(h.sec)*10**9+int(h.nanosec)
def pcd(path,a):
 h=f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {len(a)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(a)}\nDATA binary\n'.encode();path.write_bytes(h+a.astype(np.float32).tobytes())
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--bag',type=Path,required=True);ap.add_argument('--gt',type=Path,required=True);ap.add_argument('--out',type=Path,required=True);ap.add_argument('--elapsed-window',nargs=2,type=float,default=[5.5,7.0]);ap.add_argument('--sync-ms',type=float,default=10.);x=ap.parse_args();x.out.mkdir(parents=True,exist_ok=True)
 g=list(csv.DictReader(x.gt.open()));tn=np.asarray([int(r['header_ns']) for r in g],np.int64);t0=int(tn[0]);gp=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in g]);gr=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in g]);slerp=Slerp(tn.astype(float),gr);lo=t0+int(x.elapsed_window[0]*1e9);hi=t0+int(x.elapsed_window[1]*1e9)
 rd=rosbag2_py.SequentialReader();rd.open(rosbag2_py.StorageOptions(uri=str(x.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={z.name:z.type for z in rd.get_all_topics_and_types()};cls={t:get_message(types[t]) for t in TOPICS};rd.set_filter(rosbag2_py.StorageFilter(topics=TOPICS));cloud={t:{} for t in TOPICS}
 while rd.has_next():
  t,b,_=rd.read_next();m=deserialize_message(b,cls[t]);ts=stamp(m.header.stamp)
  if lo<=ts<hi:
   f={z.name:z for z in m.fields};dt=np.dtype({'names':['x','y','z','i'],'formats':['<f4','<f4','<f4','<f4'],'offsets':[f[k].offset for k in ('x','y','z','intensity')],'itemsize':m.point_step});v=np.frombuffer(m.data,dtype=dt,count=m.width*m.height);cloud[t][ts]=np.column_stack([v[k] for k in ('x','y','z','i')]).astype(np.float32)
 fronts=sorted(cloud[TOPICS[0]]);side={t:np.asarray(sorted(cloud[t]),np.int64) for t in TOPICS[1:]};records=[];outdir=x.out/'raw_sources';outdir.mkdir(exist_ok=True);tol=x.sync_ms*1e6
 for i,tf in enumerate(fronts):
  selected=[]
  for t in TOPICS[1:]:
   a=side[t];j=int(np.searchsorted(a,tf));cand=[z for z in (j-1,j) if 0<=z<len(a)]
   if not cand: break
   ts=int(a[min(cand,key=lambda z:abs(int(a[z])-tf))])
   if abs(ts-tf)>tol: break
   selected.append(ts)
  if len(selected)!=2: continue
  arrays=[cloud[TOPICS[0]][tf],cloud[TOPICS[1]][selected[0]],cloud[TOPICS[2]][selected[1]]];parts=[]
  for name,a in zip(('front','left','right'),arrays):
   tr,e=EX[name];q=a.copy();q[:,:3]=Rotation.from_euler('xyz',e,degrees=True).apply(q[:,:3])+tr;parts.append(q)
  raw=np.concatenate(parts).astype(np.float32);path=outdir/f'static_{i:03d}_{tf}.pcd';pcd(path,raw);j=int(np.clip(np.searchsorted(tn,tf),1,len(tn)-1));u=(tf-tn[j-1])/(tn[j]-tn[j-1]);p=gp[j-1]*(1-u)+gp[j]*u;q=slerp([float(tf)])[0].as_quat();rec={'label':f's{i:03d}','header_ns':tf,'elapsed_s':(tf-t0)*1e-9,'source_pcd':str(path),'source_points_raw':len(raw),'front_ns':tf,'left_ns':selected[0],'right_ns':selected[1],'front_left_gap_ms':(selected[0]-tf)/1e6,'front_right_gap_ms':(selected[1]-tf)/1e6,'seed_x':p[0],'seed_y':p[1],'seed_z':p[2],'seed_qx':q[0],'seed_qy':q[1],'seed_qz':q[2],'seed_qw':q[3],'gt_seed_policy':'same-header GT; offline basin diagnostic only'};records.append(rec)
 with (x.out/'static_sequence_manifest.csv').open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(records[0]));w.writeheader();w.writerows(records)
 print({'frames':len(records),'window_s':x.elapsed_window,'max_abs_sensor_gap_ms':max(max(abs(r['front_left_gap_ms']),abs(r['front_right_gap_ms'])) for r in records),'median_raw_points':float(np.median([r['source_points_raw'] for r in records])),'gt_seed_is_offline_only':True})
if __name__=='__main__':main()
