#!/usr/bin/env python3
import argparse,csv,json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

def stamp(h): return int(h.sec)*1_000_000_000+int(h.nanosec)
def main():
 p=argparse.ArgumentParser();p.add_argument('--bag',type=Path,required=True);p.add_argument('--reconstruction',type=Path,required=True);p.add_argument('--out',type=Path,required=True);a=p.parse_args()
 rec=json.loads(a.reconstruction.read_text()); sources=rec['sentinel_sources']; reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(a.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));types={x.name:x.type for x in reader.get_all_topics_and_types()};topics=['/localization/lidar_match','/localization/eskf/seed_odom'];cls={x:get_message(types[x]) for x in topics};matches=[];seeds=[];reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
 while reader.has_next():
  topic,b,_=reader.read_next();m=deserialize_message(b,cls[topic])
  if topic==topics[0]:
   z=m.pose.pose.pose;matches.append({'header_ns':stamp(m.pose.header.stamp),'valid':bool(m.matcher_valid),'converged':bool(m.converged),'match_x':z.position.x,'match_y':z.position.y,'match_z':z.position.z,'match_qx':z.orientation.x,'match_qy':z.orientation.y,'match_qz':z.orientation.z,'match_qw':z.orientation.w,'fitness':float(m.fitness) if m.fitness_available else float('nan')})
  else:
   z=m.pose.pose;seeds.append((stamp(m.header.stamp),z.position.x,z.position.y,z.position.z,z.orientation.x,z.orientation.y,z.orientation.z,z.orientation.w))
 mt=np.asarray([x['header_ns'] for x in matches],np.int64);st=np.asarray([x[0] for x in seeds],np.int64);rows=[]
 for src in sources:
  sh=int(src['header_ns']); mi=int(np.argmin(abs(mt-sh)));m=matches[mi]; si=int(np.argmin(abs(st-m['header_ns'])));s=seeds[si];
  row={'label':src['label'],'source_header_ns':sh,'header_ns':m['header_ns'],'source_to_match_ms':(m['header_ns']-sh)/1e6,'seed_header_ns':s[0],'seed_to_scan_ms':(s[0]-m['header_ns'])/1e6,'source_pcd':src['source_pcd'],'raw_source_n':src['raw_base_points'],'recorded_valid':m['valid'],'recorded_converged':m['converged'],'recorded_fitness':m['fitness']}
  for k,v in zip(['seed_x','seed_y','seed_z','seed_qx','seed_qy','seed_qz','seed_qw'],s[1:]):row[k]=v
  for k in ['match_x','match_y','match_z','match_qx','match_qy','match_qz','match_qw']:row[k]=m[k]
  if abs(row['source_to_match_ms'])>10: row['qualification']='NOT_RUN_SOURCE_HEADER_MISMATCH'
  else: row['qualification']='HEADER_PAIRED_RECONSTRUCTION'
  rows.append(row)
 a.out.parent.mkdir(parents=True,exist_ok=True)
 with a.out.open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)
 print(json.dumps({'rows':len(rows),'max_abs_source_match_gap_ms':max(abs(x['source_to_match_ms']) for x in rows),'qualifications':[x['qualification'] for x in rows]},indent=2))
if __name__=='__main__':main()
