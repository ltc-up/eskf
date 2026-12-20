import numpy as np,struct,json
from pathlib import Path
from mcap.reader import make_reader
from mcap.writer import Writer
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.serialization import deserialize_message
names={'/localization/pose_twist_fusion_filter/kinematic_state':'A','/localization/eskf/seed_odom':'Seed','/localization/ndt_pose':'NDT'}
for key,topic in zip(['B','C20','C50'],['b','c_tau20','c_tau50']):names['/localization/eskf/i7/'+topic+'_delay_0ms']=key
rows={k:[] for k in names.values()}
with next(Path('ndt_capture').glob('*.mcap')).open('rb') as f:
 for schema,ch,m in make_reader(f).iter_messages(topics=list(names)):
  k=names[ch.topic];b=m.data[4:];s,n=struct.unpack_from('<iI',b);u=s*10**9+n;i=8
  for _ in range(1 if k=='NDT' else 2):i=(i+4+struct.unpack_from('<I',b,i)[0]+3)&~3
  i=(i+7)&~7
  x=struct.unpack_from('<7d',b,i)
  if k!='NDT':x+=struct.unpack_from('<6d',b,i+344)
  if len(rows[k])%20000==0:
   msg=deserialize_message(m.data,PoseWithCovarianceStamped if k=='NDT' else Odometry)
   assert x[0]==msg.pose.pose.position.x and (k=='NDT' or x[-1]==msg.twist.twist.angular.z)
  rows[k].append((u,x,schema,m.data))
slots=np.load('slots.npy')
for k in ('B','C20','C50'):
 u,c=np.unique([r[0] for r in rows[k]],return_counts=True);slots=np.intersect1d(slots,u[c==1])
print('recorded same imu',len(slots),np.diff(slots).max())
common=set(slots);out=[]
for k,a in rows.items():
 orig=len(a)
 if k in ('B','C20','C50'):a=[v for v in a if v[0] in common]
 t=np.array([v[0] for v in a]);x=np.asarray([v[1] for v in a])
 print(k,orig,len(t),sum(np.diff(t)<=0),t[0],t[-1],np.diff(t).max(),flush=True)
 if k in ('B','C20','C50'):assert np.array_equal(slots,t)
 np.savez(k+'.npz',t=t,x=x)
 out.extend((u,k,s,b) for u,_,s,b in a)
p=Path('Loop44_FA20_EAV25_B_C20_C50_A_Seed_NDT.mcap')
with p.open('xb') as f:
 w=Writer(f);w.start(profile='ros2');ids={}
 for u,k,s,b in sorted(out,key=lambda r:r[0]):
  if k not in ids:ids[k]=w.register_channel('/FA20/'+k,'cdr',w.register_schema(s.name,s.encoding,s.data))
  w.add_message(ids[k],u,b,u)
 w.finish()
with p.open('rb') as f:assert make_reader(f).get_summary().statistics.message_count==len(out)
