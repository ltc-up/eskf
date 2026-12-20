import rclpy,os,sys,time,numpy as np
from scipy.spatial.transform import Rotation
from mcap.reader import make_reader
from nav_msgs.msg import Odometry
from a2rl_bs_msgs.msg import EgoState,Localization
from rosgraph_msgs.msg import Clock
from rclpy.serialization import deserialize_message
from pathlib import Path
msgs=[]
with next((Path(sys.argv[1])/'ndt_capture').glob('*.mcap')).open('rb') as f:
 for _,_,m in make_reader(f).iter_messages(topics=['/localization/pose_twist_fusion_filter/kinematic_state']):
  x=deserialize_message(m.data,Odometry)
  if x.header.stamp.sec>=1763206000:msgs.append(x)
  if len(msgs)==60:break
rclpy.init();n=rclpy.create_node('fa21_probe')
pub=n.create_publisher(Odometry,'/localization/pose_twist_fusion_filter/kinematic_state',10)
clock=n.create_publisher(Clock,'/clock',10)
s={};p={}
for topic,T,d in [('ego_state',EgoState,s),('ego_loc',Localization,p)]:
 n.create_subscription(T,'/flyeagle/a2rl/observer/'+topic,lambda x,d=d:d.update({x.timestamp.nanoseconds:x}),10)
def spin(dt):
 end=time.monotonic()+dt
 while time.monotonic()<end:rclpy.spin_once(n,timeout_sec=.002)
spin(1)
assert pub.get_subscription_count()==1
for x in msgs:
 clock.publish(Clock(clock=x.header.stamp));spin(.003);pub.publish(x);spin(.012)
def vec(x):return np.array([x.x,x.y,x.z])
print(len(s),len(p),list(s)[:3])
errors=[]
for x in msgs:
 h=x.header.stamp.sec*10**9+x.header.stamp.nanosec
 if h in s and h in p:
  o=x.pose.pose;v=x.twist.twist;q=o.orientation;r=np.array([1.332,0,0])
  errors.append([np.linalg.norm(vec(p[h].position)-vec(o.position)-Rotation.from_quat([q.x,q.y,q.z,q.w]).apply(r)),np.linalg.norm(vec(s[h].velocity)-vec(v.linear)-np.cross(vec(v.angular),r)),np.linalg.norm(vec(s[h].angular_rate)-vec(v.angular))])
print('paired',len(errors),'max p v omega',np.max(errors,axis=0))
assert len(errors)>40 and np.all(np.max(errors,axis=0)<[.0002,.00001,.000001])
n.destroy_node();rclpy.shutdown()
