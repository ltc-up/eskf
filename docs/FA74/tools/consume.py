from pathlib import Path
import os,sys,time,subprocess as sp,signal
O=Path(os.environ.get('FA74_DIR','/media/ltc/新加卷/autoeagle/eskf_data/experiments/FA74'))
arm=sys.argv[1];start=sys.argv[2];duration=sys.argv[3]
assert arm in ('normal','fault','l44')
B=O/('closed_v3_'+('sim_closed' if arm=='normal' else 'fault'))/'ros_full/bag'
D=O/f'review_{arm}_{start}_{duration}';D.mkdir(exist_ok=False)
env={**os.environ,'ROS_DOMAIN_ID':'161','ROS_AUTOMATIC_DISCOVERY_RANGE':'LOCALHOST','RMW_IMPLEMENTATION':'rmw_cyclonedds_cpp','FA68_ISOLATED':'1'}
P={}
def begin(k,args):
 p=sp.Popen(args,stdout=(D/(k+'.log')).open('w'),stderr=sp.STDOUT,env={**env,'ROS_LOG_DIR':str(D/(k+'_roslog'))},start_new_session=True);P[k]=p;return p
try:
 begin('gate',[os.environ['PAIR_NODE'],'--ros-args','-r','__ns:=/A','-p','use_sim_time:=true','-p','raw_topic:=/A/odom'])
 begin('observer',[str(O/'causal_observer/paired_observer_causal'),'--paired-d','--ros-args','-p','use_sim_time:=true','--log-level','error','-r','/raw:=/A/odom','-r','/shadow/D:=/A/shadow/D_checked','-r','/shadow/D_health:=/A/shadow/D_checked_health'])
 begin('record',['ros2','bag','record','--storage','mcap','--storage-preset-profile','zstd_fast','-o',str(D/'bag'),'--topics','/clock','/A/odom','/A/shadow/D','/A/shadow/D_health','/A/shadow/D_checked','/A/shadow/D_checked_health','/flyeagle/a2rl/observer/ego_state','/flyeagle/a2rl/observer/status','/flyeagle/a2rl/observer/ego_loc'])
 time.sleep(3)
 p=begin('play',['ros2','bag','play',str(B),'--disable-keyboard-controls','--rate','1.0','--start-offset',start,'--playback-duration',duration,'--topics','/clock','/A/odom','/A/shadow/D','/A/shadow/D_health'])
 while p.poll() is None:
  for k,n in P.items():
   if k!='play' and n.poll() is not None:raise RuntimeError(k+' exited')
  time.sleep(.5)
 if p.returncode:raise RuntimeError('player failed')
 time.sleep(1)
finally:
 for k,p in P.items():
  if p.poll() is None:
   try:os.killpg(p.pid,signal.SIGINT)
   except ProcessLookupError:pass
 time.sleep(3)
 for p in P.values():
  if p.poll() is None:
   try:os.killpg(p.pid,signal.SIGTERM)
   except ProcessLookupError:pass
  p.wait(timeout=5)
print(arm,(D/'observer.log').read_text(),flush=True)
assert (D/'bag/metadata.yaml').exists()
