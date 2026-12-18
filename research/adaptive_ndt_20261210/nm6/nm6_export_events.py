#!/usr/bin/env python3
"""Export archived SIM-1 state/P and actual high-speed IMU/Kistler/LiDAR events."""
import csv,json
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu
from eav25_bsu_msgs.msg import Kistler
from geometry_msgs.msg import PoseWithCovarianceStamped
from eskf_localizer.msg import LidarMatch
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11/eskf_branches');OUT.mkdir(parents=True,exist_ok=True)
BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2');T0=1796629144.168824
WINDOWS=(85.8,118.6,197.7)
states=list(csv.DictReader(open(BASE/'states.csv')));events=list(csv.DictReader(open(BASE/'events.csv')))
topictypes={'/sensor/bosch/imu':Imu,'/sensor/kistler/measurement':Kistler,'/localization/lidar_match':LidarMatch}
r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(BASE/'output'),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=list(topictypes)))
records=[]
while r.has_next():
 topic,b,arrival=r.read_next();m=deserialize_message(b,topictypes[topic]);header=m.pose.header if topic.endswith('/lidar_match') else m.header;ns=header.stamp.sec*10**9+header.stamp.nanosec
 if not any(T0+w-0.1<=ns*1e-9<=T0+w+10.1 for w in WINDOWS):continue
 d={'stamp_ns':ns,'arrival_ns':arrival,'topic':topic}
 if topic.endswith('/imu'):
  d.update(wx=m.angular_velocity.x,wy=m.angular_velocity.y,wz=m.angular_velocity.z,fx=m.linear_acceleration.x,fy=m.linear_acceleration.y,fz=m.linear_acceleration.z)
 elif topic.endswith('/measurement'):
  d.update(vx=m.velocity_raw.x,vy=m.velocity_raw.y)
 else:
  p=m.pose.pose.pose.position;q=m.pose.pose.pose.orientation;d.update(px=p.x,py=p.y,pz=p.z,qx=q.x,qy=q.y,qz=q.z,qw=q.w,observation_id=m.observation_id,backend=m.backend,matcher_valid=int(m.matcher_valid),converged=int(m.converged),fitness_available=int(m.fitness_available),fitness=m.fitness,score_available=int(m.score_available),score=m.score,correspondences_available=int(m.correspondences_available),correspondences=m.correspondences)
 records.append(d)
for w in WINDOWS:
 target=int((T0+w)*1e9);start=min(states,key=lambda x:abs(int(x['stamp_ns'])-target));t=int(start['stamp_ns']);end=t+int(10e9)
 e=[x for x in records if t<x['stamp_ns']<=end+30000000];held=max((x for x in records if x['topic'].endswith('/imu') and x['stamp_ns']<=t),key=lambda x:x['stamp_ns']);trace=[x for x in events if t<int(x['event_stamp_ns'])<=end+30000000]
 # Require that every candidate Kistler and LiDAR Header appears in the accepted trace.
 accepted={(x['source'],int(x['event_stamp_ns'])) for x in trace if x['accepted']=='1'}
 e=[x for x in e if x['topic'].endswith('/imu') or ((('KISTLER' if x['topic'].endswith('/measurement') else 'LIDAR'),x['stamp_ns']) in accepted)]
 e.sort(key=lambda x:(x['stamp_ns'],0 if x['topic'].endswith('/imu') else 1,x['arrival_ns']))
 d=OUT/f'{w:g}';d.mkdir(exist_ok=True)
 with open(d/'initial.csv','w',newline='') as f:wr=csv.DictWriter(f,fieldnames=list(start));wr.writeheader();wr.writerow(start)
 with open(d/'events.csv','w',newline='') as f:
  fields=['stamp_ns','arrival_ns','topic','wx','wy','wz','fx','fy','fz','vx','vy','px','py','pz','qx','qy','qz','qw','observation_id','backend','matcher_valid','converged','fitness_available','fitness','score_available','score','correspondences_available','correspondences'];wr=csv.DictWriter(f,fieldnames=fields);wr.writeheader();wr.writerows(e)
 with open(d/'held_imu.csv','w',newline='') as f:wr=csv.DictWriter(f,fieldnames=list(held));wr.writeheader();wr.writerow(held)
 (d/'held_imu.json').write_text(json.dumps(held,indent=2));(d/'manifest.json').write_text(json.dumps({'target_offset_s':w,'start_ns':t,'end_ns':end,'events':len(e),'counts':{kind:sum(x['topic']==kind for x in e) for kind in topictypes},'trace_counts':{kind:sum(x['source']==kind and x['accepted']=='1' for x in trace) for kind in ['IMU','KISTLER','LIDAR']},'initial_source':'archived SIM-1 full ESKF state trace; same state/P for all branches','event_order':'Header then IMU first; arrival recorded separately'},indent=2));print(w,t,len(e),flush=True)
