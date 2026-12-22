"""Isolated ROS node smoke. Real archived radar payload/extrinsic; synthetic time/other sensors."""
import os,sqlite3,time,subprocess,copy
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2,Imu
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from eav25_bsu_msgs.msg import Kistler,KistlerStatus
from eav26_bsu_msgs.msg import WheelSpeed
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import SetBool
from nav_msgs.msg import Odometry
BAG='/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3';BASE=1763205419863639180
OUT=Path(os.environ["SMOKE_OUT"])
OUT.mkdir(parents=True,exist_ok=False)
RADARS=['radar_front','radar_back','radar_left','radar_right']
def ns(m):return int(m.header.stamp.sec)*10**9+int(m.header.stamp.nanosec)
def stamp(m,t):m.header.stamp.sec=t//10**9;m.header.stamp.nanosec=t%10**9
def data():
 c=sqlite3.connect('file:'+BAG+'?mode=ro',uri=True)
 d={n:i for i,n in c.execute('SELECT id,name FROM topics')}
 tf=TFMessage()
 for a, in c.execute('SELECT data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ?', (d['/tf_static'],BASE,BASE+5*10**9)):
  m=deserialize_message(a,TFMessage);tf.transforms.extend(m.transforms)
 # use unique actual static-edge transforms; unknown duplicates verified equal
 seen={}
 for t in tf.transforms:
  if t.child_frame_id in seen: assert t.transform==seen[t.child_frame_id].transform
  seen[t.child_frame_id]=t
 tf.transforms=list(seen.values())
 frames={}
 for k in RADARS:
  frames[k]=[deserialize_message(a,PointCloud2) for a, in c.execute('SELECT data FROM messages WHERE topic_id=? AND timestamp BETWEEN ? AND ? ORDER BY timestamp',
   (d['/sensor/'+k+'/points'],BASE+70*10**9,BASE+74*10**9))]
 groups=[];used={k:set() for k in RADARS}
 for p in frames[RADARS[0]]:
  g=[];ids=[]
  for k in RADARS:
   i=min(range(len(frames[k])),key=lambda j:abs(ns(frames[k][j])-ns(p)))
   if i in used[k] or abs(ns(frames[k][i])-ns(p))>5e6:break
   g.append(frames[k][i]);ids.append(i)
  if len(g)!=4:continue
  if max(map(ns,g))-min(map(ns,g))>5e6:continue
  for k,i in zip(RADARS,ids):used[k].add(i)
  groups.append(g)
 assert len(groups)>25
 return tf,groups

def main():
 tf,groups=data();print("raw groups",len(groups),"static TF count",len(tf.transforms),flush=True)
 rclpy.init();node=Node('radar_smoke_harness'); latest={};poses=[]
 def diag(m):
  for s in m.status:latest[s.name]=(s.message,{v.key:v.value for v in s.values})
 node.create_subscription(DiagnosticArray,'/eskf_radar_test/diagnostics',diag,10)
 # Existing formal output parameter is relative; subscribe both namespaces.
 for topic in ['/localization/pose_twist_fusion_filter/kinematic_state','/eskf_radar_test/localization/pose_twist_fusion_filter/kinematic_state']:
  node.create_subscription(Odometry,topic,poses.append,10)
 tq=QoSProfile(depth=10,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 tfpub=node.create_publisher(TFMessage,'/tf_static',tq);tfpub.publish(tf)
 posepub=node.create_publisher(PoseWithCovarianceStamped,'/initialpose3d',tq)
 lidar=node.create_publisher(PoseWithCovarianceStamped,'/localization/ndt_pose',10)
 imupub=node.create_publisher(Imu,'/sensor/bosch/imu',qos_profile_sensor_data)
 kpub=node.create_publisher(Kistler,'/sensor/kistler/measurement',qos_profile_sensor_data)
 kstatus=node.create_publisher(KistlerStatus,'/sensor/kistler/status',qos_profile_sensor_data)
 wpub=node.create_publisher(WheelSpeed,'/vehicle/eav26_bsu/wheels_speed',10)
 radpub=[node.create_publisher(PointCloud2,'/sensor/'+k+'/points',qos_profile_sensor_data) for k in RADARS]
 client=node.create_client(SetBool,'/eskf_radar_test/trigger_node')
 def start(enabled):
  p=subprocess.Popen([os.environ['ESKF_NODE_BINARY'],'--ros-args','-r','__ns:=/eskf_radar_test',
     '--params-file',os.environ['ESKF_CONFIG'],'-p','radar.enabled:='+str(enabled).lower(),'-p','radar.mode:='+os.getenv('RADAR_MODE','D')],
     stdout=open(OUT/('smoke_on.log' if enabled else 'smoke_off.log'),'w'),stderr=subprocess.STDOUT)
  deadline=time.monotonic()+10
  while not client.wait_for_service(timeout_sec=.1):
   if p.poll() is not None or time.monotonic()>deadline:raise RuntimeError('startup failed')
  return p
 def stop(p):
  p.terminate()
  try:p.wait(timeout=5)
  except subprocess.TimeoutExpired:p.kill();p.wait()
 p=start(False)
 try:
  for _ in range(20):rclpy.spin_once(node,timeout_sec=.02)
  for k in RADARS:
   assert all(s.node_namespace!='/eskf_radar_test' for s in node.get_subscriptions_info_by_topic('/sensor/'+k+'/points'))
  print('default OFF: no radar subscriptions',flush=True)
 finally:stop(p)
 time.sleep(.3);latest.clear()
 p=start(True)
 gidx=0;next_rad=0.;next_lidar=0.;next_initial=0.
 def maintain(seconds,healthy=False,rmode='all',initial=False):
  nonlocal gidx,next_rad,next_lidar,next_initial
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   t=time.time_ns();m=Imu();m.header.frame_id='imu_bosch';stamp(m,t);m.linear_acceleration.z=9.80665;imupub.publish(m)
   ks=KistlerStatus();stamp(ks,t);ks.stst=0 if healthy else 1;kstatus.publish(ks)
   k=Kistler();k.header.frame_id='kistler';stamp(k,t);kpub.publish(k)
   w=WheelSpeed();stamp(w,t);wpub.publish(w)
   if time.monotonic()>=next_lidar:
    z=PoseWithCovarianceStamped();z.header.frame_id='map';stamp(z,t-30000000);z.pose.pose.position.x=10.;z.pose.pose.orientation.w=1.
    for ix,v in [(0,.25),(7,.25),(14,.25),(21,.01),(28,.01),(35,.01)]:z.pose.covariance[ix]=v
    lidar.publish(z);next_lidar=time.monotonic()+.1
   if initial and time.monotonic()>=next_initial:
    z=PoseWithCovarianceStamped();z.header.frame_id='map';stamp(z,t);z.pose.pose.position.x=10.;z.pose.pose.orientation.w=1.;posepub.publish(z)
    initial=False
   if time.monotonic()>=next_rad:
    g=groups[gidx%len(groups)];zero=max(map(ns,g));gidx+=1
    for i,raw in enumerate(g):
     if rmode=='none' or (rmode=='drop' and i==3):continue
     x=copy.deepcopy(raw);stamp(x,t-90000000+ns(raw)-zero);radpub[i].publish(x)
    next_rad=time.monotonic()+.06
   rclpy.spin_once(node,timeout_sec=.0001);time.sleep(.004)
 def snapshot(label):
  sensor=latest.get('eskf_localizer/sensor_health',('',{}))[1]
  radar=latest.get('eskf_localizer/RADAR',('',{}))
  state=latest.get('eskf_localizer/state',('',{}))[1]
  print(label,'state',state.get('initialized'),state.get('publication_active'),'vx/vy',sensor.get('vx_source'),sensor.get('vy_source'),sensor.get('vy_valid'),'radar',radar,'odom',len(poses),flush=True)
  return int(radar[1].get('accepted',0)),sensor
 try:
  for _ in range(20):rclpy.spin_once(node,timeout_sec=.02)
  for k in RADARS:
   assert any(s.node_namespace=='/eskf_radar_test' for s in node.get_subscriptions_info_by_topic('/sensor/'+k+'/points'))
  maintain(.3,rmode='none',initial=False)
  maintain(3.,initial=True)
  req=SetBool.Request();req.data=True
  fut=client.call_async(req);rclpy.spin_until_future_complete(node,fut,timeout_sec=2.)
  print('activation',fut.done(),fut.result() if fut.done() else None,flush=True)
  maintain(1.5)
  n,s=snapshot('radar only');assert n>5 and s.get('vx_source')=='wheel' and s.get('vy_source')=='radar',latest
  assert poses,'formal pose activation failed'
  maintain(.5,healthy=True)
  old,_=snapshot('Kistler first')
  maintain(1.0,healthy=True)
  n2,s=snapshot('Kistler priority');assert n2==old and s.get('vy_source')=='kistler',latest
  maintain(1.3)
  n3,s=snapshot('radar recovery');assert n3>n2 and s.get('vy_source')=='radar',latest
  maintain(.4,rmode='drop')
  n4,s=snapshot('drop start')
  maintain(.7,rmode='drop')
  n5,s=snapshot('dropout');assert n5==n4 and s.get('vy_source')=='none' and s.get('vx_source')=='wheel',latest
  print('ROS_RADAR_SMOKE_OK actual raw radar payload; synthetic timeline/IMU/wheel/Kistler/NDT; OFF/no subs, real adapter accepts, Kistler priority, dropout no accepted and vx remains wheel',flush=True)
 finally:
  stop(p);node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
