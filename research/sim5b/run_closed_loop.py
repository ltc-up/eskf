#!/usr/bin/env python3
"""One-player SIM-1 NDT-OMP comparison. Run under the sourced external overlay."""
import argparse, hashlib, json, os, signal, subprocess, time
from pathlib import Path
import rosbag2_py, yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]/'sim1'
DATA=Path('/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B')
MAP=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
R_NED_ENU=Rotation.from_matrix([[0,1,0],[1,0,0],[0,0,-1]])
R_NWU_ENU=Rotation.from_euler('z',90,degrees=True)
LEVER=[1.5,0,0.31]
TOPICS=['/clock','/tf_static','/flyeagle/lidar_front/points','/flyeagle/lidar_left/points','/flyeagle/lidar_right/points','/sensor/bosch/imu','/sensor/kistler/measurement','/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed','/vehicle/eav26_bsu/psa_status','/flyeagle/vectornav/raw/imu','/flyeagle/vectornav/raw/attitude','/flyeagle/vectornav/raw/common','/flyeagle/vectornav/raw/gps','/flyeagle/vectornav/raw/gps2','/flyeagle/vectornav/raw/ins']
RECORD=['/clock','/initialpose3d','/localization/ndt_pose','/localization/lidar_match','/localization/pose_twist_fusion_filter/kinematic_state','/localization/eskf/seed_odom','/localization/eskf/prediction','/localization/eskf/lidar_observation','/localization/twist_estimator/twist_from_ins','/eskf_state','/diagnostics','/sensor/bosch/imu','/sensor/kistler/measurement','/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed']

def gt_start_pose():
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(DATA),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    reader.set_filter(rosbag2_py.StorageFilter(topics=['/flyeagle/ground_truth']))
    first=None
    while reader.has_next():
        _,buf,_=reader.read_next()
        m=deserialize_message(buf,get_message('geometry_msgs/msg/PoseStamped'))
        t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if first is None: first=t
        if t<first+5: continue
        p=m.pose.position; q=m.pose.orientation
        rot=R_NWU_ENU*Rotation.from_quat([q.x,q.y,q.z,q.w])
        enu=R_NED_ENU.apply([p.x,p.y,p.z])-rot.apply(LEVER)
        return t,enu,rot.as_quat()
    raise RuntimeError('GT init sample missing')

def main():
    a=argparse.ArgumentParser(); a.add_argument('backend',choices=['ekf','eskf']); a.add_argument('--duration',type=float,default=0); a.add_argument('--rate',type=float,default=1.0); a.add_argument('--tag',default='full'); a.add_argument('--kistler-vy-r',type=float,default=0.26); a.add_argument('--yaw-stddev-deg',type=float,default=1.0); a.add_argument('--reliability-first-low-speed',action='store_true'); args=a.parse_args()
    run=OUT/f'{args.backend}_ndt_omp_{args.tag}'
    if run.exists(): raise RuntimeError(f'refuse overwrite {run}')
    for n in ('ndt_profile','ros_home','ros_log'): (run/n).mkdir(parents=True,exist_ok=True)
    ndt=yaml.safe_load((ROOT/'ndt_sim.yaml').read_text())
    assert ndt['registration_backend']=='ndt_omp' and not ndt['use_gpu_ndt']
    ndt['ekf_topic_name']='/localization/eskf/seed_odom' if args.backend=='eskf' else '/localization/pose_twist_fusion_filter/kinematic_state'
    (run/'ndt.yaml').write_text(yaml.safe_dump(ndt,sort_keys=False))
    if args.backend=='eskf':
        eskf=yaml.safe_load((ROOT/'eskf_sim.yaml').read_text())
        pars=eskf['/**']['ros__parameters']; pars['research.export_lidar_matrices']=True
        pars['kistler.axis_variance_m2s2']=[0.26,args.kistler_vy_r]
        pars['kistler.reliability_first_low_speed']=args.reliability_first_low_speed
        pars['lidar']['attitude_stddev_deg']=[1.,1.,args.yaw_stddev_deg]
        pars['research.kistler_gain_path']=str(run/'kistler_gain.csv')
        pars['research.lidar_header_yaw_path']=str(run/'lidar_header_yaw.csv')
        pars['research.event_trace_path']=str(run/'events.csv'); pars['research.state_trace_path']=str(run/'states.csv')
        (run/'eskf.yaml').write_text(yaml.safe_dump(eskf,sort_keys=False))
    gt_t,init_p,init_q=gt_start_pose()
    init=dict(position=[float(x) for x in init_p],quaternion=[float(x) for x in init_q],gt_header=gt_t)
    (run/'initial_pose.json').write_text(json.dumps(init,indent=2))
    hashes={}
    for fp in (ROOT/'ndt_sim.yaml',ROOT/'lidar_fusion_sim.yaml',MAP):
        digest=hashlib.sha256()
        with fp.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1<<20),b''): digest.update(chunk)
        hashes[str(fp)]=digest.hexdigest()
    (run/'manifest.json').write_text(json.dumps(dict(backend=args.backend,matcher='ndt_omp',bag=str(DATA),map=str(MAP),hashes=hashes,init=init,raw_topics=TOPICS,record_topics=RECORD,duration=args.duration,gt_online=False,kistler_vy_R=args.kistler_vy_r,yaw_stddev_deg=args.yaw_stddev_deg,reliability_first_low_speed=args.reliability_first_low_speed,ament_prefix_path=os.environ.get('AMENT_PREFIX_PATH','')),indent=2))
    env=os.environ.copy(); env.update(ROS_DOMAIN_ID='181' if args.backend=='eskf' else '182',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',ROS_HOME=str(run/'ros_home'),ROS_LOG_DIR=str(run/'ros_log'),GOMP_SPINCOUNT='100',OMP_NUM_THREADS='4')
    procs=[]
    def start(name,argv):
        f=(run/f'{name}.log').open('w'); p=subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True); procs.append((p,f)); return p
    try:
        stack=start('stack',['ros2','launch',str(ROOT/'sim1_compare.launch.py'),f'backend:={args.backend}',f'run_dir:={run}'])
        time.sleep(25)
        if stack.poll() is not None: raise RuntimeError('stack exited before playback')
        start('record',['ros2','bag','record','-s','mcap','-o',str(run/'output'),'--topics',*RECORD]); time.sleep(3)
        cmd=['ros2','bag','play',str(DATA),'--rate',str(args.rate),'--disable-keyboard-controls','--topics',*TOPICS]
        if args.duration: cmd[4:4]=['--playback-duration',str(args.duration)]
        player=start('player',cmd)
        deadline=time.time()+60
        while time.time()<deadline:
            z=subprocess.run(['ros2','topic','echo','/clock','rosgraph_msgs/msg/Clock','--once','--field','clock'],env=env,text=True,capture_output=True,timeout=5)
            if z.returncode==0:
                import re
                sec=re.search(r'sec:\s*(\d+)',z.stdout)
                if sec and int(sec.group(1))>=int(gt_t): break
            if player.poll() is not None: raise RuntimeError('player ended before init')
            time.sleep(.2)
        else: raise RuntimeError('clock did not reach init')
        stamp={'sec':int(gt_t),'nanosec':int((gt_t%1)*1e9)}
        pose={'position':dict(zip(('x','y','z'),init_p.tolist())),'orientation':dict(zip(('x','y','z','w'),init_q.tolist()))}
        msg=yaml.safe_dump({'header':{'stamp':stamp,'frame_id':'map'},'pose':{'pose':pose,'covariance':[0.0]*36}},default_flow_style=True)
        pub=subprocess.run(['ros2','topic','pub','--once','--qos-durability','transient_local','--max-wait-time-secs','5','--keep-alive','1','/initialpose3d','geometry_msgs/msg/PoseWithCovarianceStamped',msg],env=env,text=True,capture_output=True,timeout=20)
        (run/'init_pub.log').write_text(pub.stdout+pub.stderr)
        if pub.returncode: raise RuntimeError('init pub failed')
        srv=subprocess.run(['ros2','service','call','/trigger_node','std_srvs/srv/SetBool','{data: true}'],env=env,text=True,capture_output=True,timeout=20)
        (run/'activation.log').write_text(srv.stdout+srv.stderr)
        if srv.returncode: raise RuntimeError('activation failed')
        if args.backend=='ekf':
            mode=subprocess.run(['ros2','param','get','/ekf_localizer','use_ndt'],env=env,text=True,capture_output=True,timeout=10)
            (run/'ekf_mode.log').write_text(mode.stdout+mode.stderr)
        while player.poll() is None:
            if stack.poll() is not None: raise RuntimeError('stack exited during playback')
            time.sleep(2)
        if player.returncode: raise RuntimeError(f'player exit {player.returncode}')
        time.sleep(15)
        (run/'COMPLETE').write_text('one player EOF; one initialization; one activation\n')
    except Exception as e:
        (run/'FAILED').write_text(str(e)+'\n')
        raise
    finally:
        for p,f in reversed(procs):
            if p.poll() is None:
                os.killpg(p.pid,signal.SIGINT)
                try:p.wait(timeout=10)
                except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL)
            f.close()

if __name__=='__main__': main()
