import csv,json
from pathlib import Path
import numpy as np,rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation,Slerp
B=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
O=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
E=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/events.csv')
def read(path,topic,typ):
 r=rosbag2_py.SequentialReader();r.open(rosbag2_py.StorageOptions(uri=str(path),storage_id='mcap'),rosbag2_py.ConverterOptions('',''));r.set_filter(rosbag2_py.StorageFilter(topics=[topic]));x=[]
 while r.has_next():
  _,p,_=r.read_next();x.append(deserialize_message(p,get_message(typ)))
 return x
def ts(h):return h.stamp.sec+h.stamp.nanosec*1e-9
g=read(B,'/flyeagle/ground_truth','geometry_msgs/msg/PoseStamped');tg=np.array([ts(m.header) for m in g]);q=Rotation.from_euler('z',90,degrees=True)*Rotation.from_quat([[m.pose.orientation.x,m.pose.orientation.y,m.pose.orientation.z,m.pose.orientation.w] for m in g])
p=np.array([[m.pose.position.y,m.pose.position.x,-m.pose.position.z] for m in g]);p-=q.apply([1.5,0,.31]);v=np.gradient(p,tg,axis=0);speed=np.linalg.norm(v[:,:2],axis=1);yaw_gt=np.unwrap(q.as_euler('xyz')[:,2]);curv=np.abs(np.gradient(yaw_gt,tg))/np.maximum(speed,.5)
o=read(O,'/localization/pose_twist_fusion_filter/kinematic_state','nav_msgs/msg/Odometry');to=np.array([ts(m.header) for m in o]);qo=Rotation.from_quat([[m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w] for m in o]);valid=(to>=tg[0])&(to<=tg[-1]);to=to[valid];qo=qo[valid];diff=(qo*Slerp(tg,q)(to).inv()).as_euler('xyz',degrees=True)[:,2];diff=(diff+180)%360-180
with E.open() as f: lid=np.array(sorted({int(x['event_stamp_ns'])*1e-9 for x in csv.DictReader(f) if x['source']=='LIDAR' and x['accepted']=='1'}))
i=np.searchsorted(lid,to,side='right')-1;age=np.where(i>=0,to-lid[np.maximum(i,0)],np.nan)
si=np.searchsorted(tg,to).clip(0,len(tg)-1);high_bend=(speed[si]>=25)&(curv[si]>=.005);high_straight=(speed[si]>=25)&(curv[si]<.005)
out={'state_count':len(to),'lidar_count':len(lid),'age_p95_ms':float(np.nanpercentile(age,95)*1000),'bins':{}}
for group,gmask in [('all',np.ones(len(to),bool)),('high_bend',high_bend),('high_straight',high_straight)]:
 out['bins'][group]={}
 for lo,hi in [(0,.02),(.02,.05),(.05,.08),(.08,.12),(.12,.2)]:
  z=(age>=lo)&(age<hi)&gmask;d=diff[z];out['bins'][group][f'{lo*1000:.0f}-{hi*1000:.0f}ms']={'n':int(len(d)),'rmse_deg':float(np.sqrt(np.mean(d*d))),'p95_abs_deg':float(np.percentile(abs(d),95))} if len(d) else None
print(json.dumps(out,indent=2));Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B/yaw_age_conditions.json').write_text(json.dumps(out,indent=2))
