#!/usr/bin/env python3
"""Join complete held-out fused sources to recorded native Match, Seed and profile rows."""
import argparse,csv
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def stamp(h):return int(h.sec)*10**9+int(h.nanosec)
def main():
 a=argparse.ArgumentParser();a.add_argument('--sources',type=Path,required=True);a.add_argument('--bag',type=Path,required=True);a.add_argument('--profile',type=Path,required=True);a.add_argument('--out',type=Path,required=True);a.add_argument('--max-source-gap-ms',type=float,default=10.);x=a.parse_args();src=list(csv.DictReader(x.sources.open()));r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(x.bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));topics=['/localization/lidar_match','/localization/eskf/seed_odom'];types={z.name:z.type for z in r.get_all_topics_and_types()};cls={t:get_message(types[t]) for t in topics};r.set_filter(rosbag2_py.StorageFilter(topics=topics));matches=[];seeds=[]
 while r.has_next():
  t,b,_=r.read_next();m=deserialize_message(b,cls[t])
  if t==topics[0]:
   z=m.pose.pose.pose;matches.append({'t':stamp(m.pose.header.stamp),'observation_id':int(m.observation_id),'valid':bool(m.matcher_valid),'converged':bool(m.converged),'match_x':z.position.x,'match_y':z.position.y,'match_z':z.position.z,'match_qx':z.orientation.x,'match_qy':z.orientation.y,'match_qz':z.orientation.z,'match_qw':z.orientation.w,'fitness':float(m.fitness) if m.fitness_available else float('nan')})
  else:
   z=m.pose.pose;seeds.append({'t':stamp(m.header.stamp),'seed_x':z.position.x,'seed_y':z.position.y,'seed_z':z.position.z,'seed_qx':z.orientation.x,'seed_qy':z.orientation.y,'seed_qz':z.orientation.z,'seed_qw':z.orientation.w})
 mt=np.array([q['t'] for q in matches],np.int64);st=np.array([q['t'] for q in seeds],np.int64);profiles={int(q['sensor_stamp_ns']):q for q in csv.DictReader(x.profile.open())};out=[]
 for i,s in enumerate(src):
  ht=int(s['header_ns']);mi=int(np.argmin(abs(mt-ht)));m=matches[mi];si=int(np.argmin(abs(st-m['t'])));sd=seeds[si];profile=profiles.get(m['t']);row={'label':f'f{i:04d}','source_header_ns':ht,'header_ns':m['t'],'source_to_match_ms':(m['t']-ht)/1e6,'source_pcd':s['source_pcd'],'raw_source_n':int(s['raw_base_points']),'source_front_left_gap_ms':float(s['front_left_gap_ms']),'source_front_right_gap_ms':float(s['front_right_gap_ms']),'observation_id':m['observation_id'],'recorded_valid':m['valid'],'recorded_converged':m['converged'],'recorded_fitness':m['fitness'],'seed_header_ns':sd['t'],'seed_to_scan_ms':(sd['t']-m['t'])/1e6,**{k:v for k,v in sd.items() if k!='t'}}
  row.update({k:m[k] for k in ('match_x','match_y','match_z','match_qx','match_qy','match_qz','match_qw')})
  if profile:
   row.update({'production_source_points':int(profile['source_points']),'production_target_points':int(profile['target_points']),'production_iterations':int(profile['iterations']),'production_converged':profile['converged'],'production_ndt_x':float(profile['ndt_x']),'production_ndt_y':float(profile['ndt_y']),'production_ndt_z':float(profile['ndt_z']),'production_ndt_yaw':float(profile['ndt_yaw'])})
  else:row['production_source_points']='';row['production_target_points']='';row['production_iterations']='';row['production_converged']='';
  row['qualification']='HEADER_MATCHED' if abs(row['source_to_match_ms'])<=x.max_source_gap_ms else 'NOT_RUN_SOURCE_HEADER_MISMATCH';out.append(row)
 x.out.parent.mkdir(parents=True,exist_ok=True)
 with x.out.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(out[0]));w.writeheader();w.writerows(out)
 print({'rows':len(out),'header_matched':sum(z['qualification']=='HEADER_MATCHED' for z in out),'missing_profile':sum(not z.get('production_source_points') for z in out),'source_points_match_production':sum(str(z.get('production_source_points'))==str(z['raw_source_n']) for z in out if z.get('production_source_points')),'seed_gap_abs_p99_ms':float(np.percentile(np.abs([z['seed_to_scan_ms'] for z in out]),99))})
if __name__=='__main__':main()
