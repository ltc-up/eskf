#!/usr/bin/env python3
"""Extract header-matched three-LiDAR base_link sources in a frozen SIM-0 interval."""
import argparse,csv
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation
TOPICS=['/flyeagle/lidar_front/points','/flyeagle/lidar_left/points','/flyeagle/lidar_right/points']
EX={'front':([2.123,0,.976],[180,-90,0]),'left':([1.56,.13,1.03],[-60,-90,0]),'right':([1.56,-.13,1.03],[60,-90,0])}
def stamp(h): return int(h.sec)*10**9+int(h.nanosec)
def read_pc(m):
 f={x.name:x for x in m.fields};dt=np.dtype({'names':['x','y','z','i'],'formats':['<f4','<f4','<f4','<f4'],'offsets':[f[k].offset for k in ('x','y','z','intensity')],'itemsize':m.point_step});a=np.frombuffer(m.data,dtype=dt,count=m.width*m.height);return np.column_stack([a[k].astype(np.float32,copy=False) for k in ('x','y','z','i')])
def header(n):return (f'# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n').encode()
def main():
 a=argparse.ArgumentParser();a.add_argument('--bag',type=Path,required=True);a.add_argument('--gt',type=Path,required=True);a.add_argument('--out',type=Path,required=True);a.add_argument('--interval',nargs=2,type=float,default=[316.4,395.5]);a.add_argument('--sync-tolerance-ms',type=float,default=10.);x=a.parse_args();x.out.mkdir(parents=True,exist_ok=True)
 with x.gt.open(newline='') as f:gt=list(csv.DictReader(f))
 t0=int(gt[0]['header_ns']);lo=t0+int(x.interval[0]*1e9);hi=t0+int(x.interval[1]*1e9)
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(x.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={z.name:z.type for z in r.get_all_topics_and_types()};cls={t:get_message(types[t]) for t in TOPICS};r.set_filter(rosbag2_py.StorageFilter(topics=TOPICS));clouds={t:{} for t in TOPICS}
 while r.has_next():
  topic,b,_=r.read_next();m=deserialize_message(b,cls[topic]);ts=stamp(m.header.stamp)
  if lo<=ts<hi: clouds[topic][ts]=read_pc(m)
 fronts=sorted(clouds[TOPICS[0]]);left=np.array(sorted(clouds[TOPICS[1]]),np.int64);right=np.array(sorted(clouds[TOPICS[2]]),np.int64);rots={k:Rotation.from_euler('xyz',v[1],degrees=True).as_matrix() for k,v in EX.items()};tol=x.sync_tolerance_ms*1e6;rows=[];out=x.out/'heldout_sources';out.mkdir(parents=True,exist_ok=True)
 for i,tf in enumerate(fronts):
  choices=[]
  for arr in (left,right):
   j=int(np.searchsorted(arr,tf));js=[k for k in (j-1,j) if 0<=k<len(arr)];ts=int(arr[min(js,key=lambda k:abs(int(arr[k])-tf))]) if js else -1;choices.append(ts if ts>=0 and abs(ts-tf)<=tol else None)
  tl,tr=choices
  if tl is None or tr is None:continue
  arrays=[clouds[TOPICS[0]][tf],clouds[TOPICS[1]][tl],clouds[TOPICS[2]][tr]];base=[]
  for name,pc in zip(('front','left','right'),arrays):
   xyz=pc[:,:3]@rots[name].T+np.asarray(EX[name][0],np.float32);base.append(np.column_stack([xyz,pc[:,3]]))
  fused=np.concatenate(base).astype(np.float32,copy=False);path=out/f'{tf}.pcd'
  with path.open('wb') as f:f.write(header(len(fused)));f.write(fused.tobytes())
  rows.append({'header_ns':tf,'elapsed_s':(tf-t0)/1e9,'front_ns':tf,'left_ns':tl,'right_ns':tr,'front_left_gap_ms':(tl-tf)/1e6,'front_right_gap_ms':(tr-tf)/1e6,'source_pcd':str(path),'raw_base_points':len(fused)})
 with (x.out/'heldout_sources.csv').open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print({'frames':len(rows),'interval_s':x.interval,'source_points_median':float(np.median([z['raw_base_points'] for z in rows])),'max_sync_abs_ms':float(max(max(abs(z['front_left_gap_ms']),abs(z['front_right_gap_ms'])) for z in rows)),'sources_dir':str(out)})
if __name__=='__main__':main()
