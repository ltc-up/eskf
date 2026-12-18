#!/usr/bin/env python3
"""Single-player Loop8 closed-loop run with one manual start-line pose."""
import os, sys, subprocess, time, signal, re, hashlib
from pathlib import Path
import yaml, rosbag2_py
from rosidl_runtime_py.utilities import get_message
from rclpy.serialization import deserialize_message

ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/archive/phase_i9p2_closed_loop_2026-12-05')
WS=Path('/home/ltc/flyagle/auto-eagle')
BAG=Path('/media/ltc/T7/loop8_loc')
MAP=Path('/home/ltc/flyagle/data/map_data/map_1224.pcd')
C=sys.argv[1]
if C not in ('A','R1','R5'): raise SystemExit('candidate must be A, R1, or R5')
RUN_NAME=os.environ.get('I9P2_RUN_NAME', f'{C}_startline_full_loop8')
OUT=ARCH/'replays'/RUN_NAME
if OUT.exists(): raise SystemExit(f'refuse overwrite {OUT}')
OUT.mkdir(parents=True); (OUT/'ndt_profile').mkdir(); (OUT/'ros_home').mkdir(); (OUT/'ros_log').mkdir()
ndt=Path('/media/ltc/新加卷/autoeagle/eskf_data/archive/local_checkout_legacy_20261217/research/i6_1bc/loop8_effective_lidar_ndt.yaml')
deskew=Path('/media/ltc/新加卷/autoeagle/eskf_data/archive/local_checkout_legacy_20261217/research/i6_1bc/loop8_params_eskf.yaml')
(OUT/'ndt_config.yaml').write_bytes(ndt.read_bytes()); (OUT/'deskew_config.yaml').write_bytes(deskew.read_bytes())
config_name={'A':'A_legacy.yaml','R1':'R1.yaml','R5':'R5.yaml'}[C]
ecfg=yaml.safe_load((ARCH/'configs'/config_name).read_text())
p=ecfg['/**']['ros__parameters']; p['lidar']['atomic_input']=True
p['lidar']['diagnostics']=True
(OUT/'eskf_config.yaml').write_text(yaml.safe_dump(ecfg,sort_keys=False))
def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
manifest=(f'candidate={C} config={config_name} lidar_mode={p["lidar"]["mode"]}\nexternal_baseline=252dec9 I9 startup initialization\n'
 f'bag={BAG}\nmap={MAP}\nmap_sha256={sha(MAP)}\n'
 f'ndt_config_source={ndt}\nndt_config_sha256={sha(ndt)}\n'
 f'deskew_config_source={deskew}\ndeskew_config_sha256={sha(deskew)}\n'
 'playback=single ros2 bag player from offset 0, rate 1, all run to EOF\n'
 'initial_pose=production Loop8 ESKF map->base pose at live /clock near offset 3 s, one ros2 topic pub\n'
 'global_init=disabled\nproduction_ekf_topics=not played\nndt_seed=live ESKF seed_odom only\n')
(OUT/'manifest.txt').write_text(manifest)
env=os.environ.copy(); env.update(ROS_DOMAIN_ID='47',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
 ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',ROS_HOME=str(OUT/'ros_home'),ROS_LOG_DIR=str(OUT/'ros_log'),GOMP_SPINCOUNT='100')
processes=[]
def start(name,cmd):
 f=(OUT/f'{name}.log').open('w'); q=subprocess.Popen(cmd,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True); processes.append((name,q,f)); return q
def stop():
 for _,q,_ in reversed(processes):
  if q.poll() is None:
   try: os.killpg(q.pid,signal.SIGINT)
   except ProcessLookupError: pass
 for _,q,f in reversed(processes):
  try: q.wait(timeout=15)
  except subprocess.TimeoutExpired:
   try: os.killpg(q.pid,signal.SIGTERM)
   except ProcessLookupError: pass
   q.wait(timeout=5)
  f.close()
def clock_ns():
 r=subprocess.run(['ros2','topic','echo','--once','/clock','--field','clock'],env=env,text=True,capture_output=True,timeout=20,check=True)
 m=re.search(r'sec:\s*(\d+)\s+nanosec:\s*(\d+)',r.stdout)
 if not m: raise RuntimeError('cannot parse /clock '+r.stdout)
 return int(m.group(1))*1_000_000_000+int(m.group(2))
def source_pose(ns):
 topic='/localization/pose_twist_fusion_filter/kinematic_state'
 rr=rosbag2_py.SequentialReader(); rr.open(rosbag2_py.StorageOptions(uri=str(BAG),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
 types={x.name:x.type for x in rr.get_all_topics_and_types()}; rr.set_filter(rosbag2_py.StorageFilter(topics=[topic])); rr.seek(ns); T=get_message(types[topic]); best=None
 for _ in range(40):
  if not rr.has_next(): break
  _,data,_=rr.read_next(); m=deserialize_message(data,T); h=m.header.stamp; hn=h.sec*1_000_000_000+h.nanosec; d=abs(hn-ns)
  if best is None or d<best[0]: best=(d,m)
  if hn>ns+10_000_000: break
 if best is None or best[0]>30_000_000: raise RuntimeError('no production pose near live clock')
 return best[1]
try:
 launchfile=WS/'src/a2rl_localization/eskf_localizer/research/i6_9b_loop10/loop10_eskf.launch.py'
 launch=start('stack',['ros2','launch',str(launchfile),f'ndt_config:={OUT}/ndt_config.yaml',
  f'eskf_config:={OUT}/eskf_config.yaml',f'deskew_config:={OUT}/deskew_config.yaml',
  f'ndt_log_dir:={OUT}/ndt_profile','use_sim_time:=true','publish_atomic_match:=true',
  'atomic_match_topic:=/localization/lidar_match','start_global_init:=false','eskf_namespace:=/'])
 for _ in range(300):
  txt=(OUT/'stack.log').read_text(errors='replace')
  if 'LocalMapManager started' in txt: break
  if launch.poll() is not None: raise RuntimeError('stack exited before map ready')
  time.sleep(1)
 else: raise RuntimeError('map load timed out')
 time.sleep(1)
 topics=['/clock','/initialpose3d','/localization/pose_twist_fusion_filter/kinematic_state',
  '/localization/eskf/seed_odom','/localization/ndt_pose','/localization/lidar_match',
  '/localization/eskf/lidar_observation','/localization/eskf/prediction',
  '/localization/twist_estimator/twist_from_ins','/eskf_state','/diagnostics',
  '/localization/ndt_score','/localization/ndt_matching_time','/sensor/kistler/measurement',
  '/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed','/sensor/bosch/imu','/vectornav/raw/imu']
 rec=start('record',['ros2','bag','record','-s','mcap','-o',str(OUT/'ros_outputs'),'--topics',*topics]); time.sleep(2)
 inputs=['/vectornav/raw/attitude','/vectornav/raw/common','/vectornav/raw/gps','/vectornav/raw/gps2',
  '/vectornav/raw/imu','/vectornav/raw/ins','/sensor/bosch/imu','/sensor/kistler/measurement',
  '/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed','/sensor/lidar_front/points',
  '/sensor/lidar_left/points','/sensor/lidar_right/points']
 player=start('single_player',['ros2','bag','play',str(BAG),'--rate','1','--clock','200',
  '--disable-keyboard-controls','--topics',*inputs])
 # The start area is stationary. Wait for both sensors and pose history on this one continuous clock.
 base=1791995938851263474; target=base+3_000_000_000
 deadline=time.time()+60
 while time.time()<deadline:
  now=clock_ns()
  if now>=target: break
  if player.poll() is not None: raise RuntimeError('single player ended before start pose time')
 else: raise RuntimeError('single-player clock did not reach start pose time')
 seed=source_pose(now); po=seed.pose.pose; cov=list(seed.pose.covariance)
 msg=(f"{{header: {{stamp: {{sec: {now//10**9}, nanosec: {now%10**9}}}, frame_id: map}}, pose: "
  f"{{pose: {{position: {{x: {po.position.x:.17g}, y: {po.position.y:.17g}, z: {po.position.z:.17g}}}, "
  f"orientation: {{x: {po.orientation.x:.17g}, y: {po.orientation.y:.17g}, z: {po.orientation.z:.17g}, w: {po.orientation.w:.17g}}}}}, covariance: {cov}}}}}")
 (OUT/'initial_pose.txt').write_text(f'live_clock_ns={now}\nsource_header={seed.header.stamp.sec}.{seed.header.stamp.nanosec:09d}\nmessage={msg}\n')
 pub=subprocess.run(['ros2','topic','pub','--once','--qos-durability','transient_local','--max-wait-time-secs','5',
  '--keep-alive','1','/initialpose3d','geometry_msgs/msg/PoseWithCovarianceStamped',msg],env=env,text=True,capture_output=True,timeout=15)
 (OUT/'initial_pose_publish.log').write_text(pub.stdout+pub.stderr)
 if pub.returncode: raise RuntimeError('initial pose publish failed '+pub.stderr)
 deadline=time.time()+30
 while time.time()<deadline:
  txt=(OUT/'stack.log').read_text(errors='replace')
  if 'ESKF_INITIALIZED' in txt: break
  if player.poll() is not None: raise RuntimeError('player ended before ESKF initialized')
  time.sleep(.2)
 else: raise RuntimeError('ESKF initialization timeout')
 # One idempotent I9 persistent request; node activates itself when health is satisfied.
 call=subprocess.run(['ros2','service','call','/trigger_node','std_srvs/srv/SetBool','{data: true}'],env=env,text=True,capture_output=True,timeout=15)
 (OUT/'activation.log').write_text(call.stdout+call.stderr)
 if call.returncode: raise RuntimeError('persistent activation request failed')
 (OUT/'RUNNING').write_text(f'init_clock_ns={now}\ninit_source_header={seed.header.stamp.sec}.{seed.header.stamp.nanosec:09d}\nactivation_request_sent=true\n')
 print('I9 initialization accepted; one activation request sent; single player continues to bag EOF',flush=True)
 while player.poll() is None:
  if launch.poll() is not None or rec.poll() is not None: raise RuntimeError('stack or recorder exited during replay')
  time.sleep(5)
 if player.returncode: raise RuntimeError(f'player exited {player.returncode}')
 time.sleep(2); (OUT/'COMPLETE').write_text('single-player full bag playback reached EOF\n')
 print('Loop8 complete',flush=True)
except BaseException as e:
 (OUT/'FAILED').write_text(str(e)+'\n'); raise
finally: stop()
