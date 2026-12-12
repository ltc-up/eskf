#!/usr/bin/env python3
"""One-player SIM-1 NDT-OMP comparison. Run under the sourced external overlay."""
import argparse, hashlib, json, os, signal, subprocess, time
from pathlib import Path
import rosbag2_py, yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parent
SIM1_ROOT=ROOT.parent/'sim1'
DATA=Path('/media/ltc/新加卷/autoeagle/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag')
OUT=Path('/media/ltc/新加卷/autoeagle/phase_adaptive_ndt_e1_2026-12-10')
MAP=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
R_NED_ENU=Rotation.from_matrix([[0,1,0],[1,0,0],[0,0,-1]])
R_NWU_ENU=Rotation.from_euler('z',90,degrees=True)
LEVER=[1.5,0,0.31]
# Chosen only from GT speed/curvature before candidate scoring; seconds from bag GT start.
WINDOWS_OFFSETS=[(8.0,9.0),(49.0,50.0),(85.8,86.8),(94.9,95.9),
                 (118.6,119.6),(145.2,146.2),(197.7,198.7)]
TOPICS=['/clock','/tf_static','/flyeagle/lidar_front/points','/flyeagle/lidar_left/points','/flyeagle/lidar_right/points','/sensor/bosch/imu','/sensor/kistler/imu','/sensor/kistler/measurement','/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed','/vehicle/eav26_bsu/psa_status','/flyeagle/vectornav/raw/imu','/flyeagle/vectornav/raw/attitude','/flyeagle/vectornav/raw/common','/flyeagle/vectornav/raw/gps','/flyeagle/vectornav/raw/gps2','/flyeagle/vectornav/raw/ins']
RECORD=['/clock','/initialpose3d','/localization/ndt_pose','/localization/lidar_match','/localization/pose_twist_fusion_filter/kinematic_state','/localization/eskf/seed_odom','/localization/eskf/prediction','/localization/eskf/lidar_observation','/localization/twist_estimator/twist_from_ins','/eskf_state','/diagnostics','/sensor/bosch/imu','/sensor/kistler/imu','/sensor/kistler/measurement','/sensor/kistler/status','/vehicle/eav26_bsu/wheels_speed']
OPTIONAL_REPLAY_TOPICS={'/flyeagle/vectornav/raw/ins'}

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
        return t,enu,rot.as_quat(),first
    raise RuntimeError('GT init sample missing')

def preflight_effective_yaml(run, ndt, eskf):
    """Validate the exact experiment YAML and bag topic contract before nodes start."""
    fusion_path = SIM1_ROOT/'lidar_fusion_sim.yaml'
    fusion = yaml.safe_load(fusion_path.read_text())
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(DATA),storage_id='mcap'),
                rosbag2_py.ConverterOptions('',''))
    topic_types={x.name:x.type for x in reader.get_all_topics_and_types()}
    missing=[t for t in TOPICS if t not in topic_types and t not in OPTIONAL_REPLAY_TOPICS]
    if missing:
        raise RuntimeError(f'YAML preflight: required bag topics missing: {missing}')
    play_topics=[t for t in TOPICS if t in topic_types]
    map_path=Path(ndt['pcd_path'])
    if not map_path.is_file():
        raise RuntimeError(f'YAML preflight: configured map does not exist: {map_path}')
    fusion_inputs=list(fusion['lidar_topic_name']) + [
        fusion['common_topic_name'], fusion['kistler_imu_topic_name'],
        fusion['kistler_topic_name'], fusion['bosch_imu_topic_name']]
    absent_fusion=[t for t in fusion_inputs if t not in topic_types]
    if absent_fusion:
        raise RuntimeError(f'YAML preflight: fusion YAML references absent bag topics: {absent_fusion}')
    if ndt['fusion_lidar_topic'] != fusion['publish_lidar_fusion_topic']:
        raise RuntimeError('YAML preflight: NDT fusion_lidar_topic does not match fusion output topic')
    if ndt['registration_backend'] != 'ndt_omp' or bool(ndt['use_gpu_ndt']):
        raise RuntimeError('YAML preflight: expected CPU NDT-OMP backend')
    if eskf is not None:
        pars=eskf['/**']['ros__parameters']
        topics=pars['topics']
        for key in ('bosch_imu','kistler','kistler_status','wheel'):
            if topics[key] not in topic_types:
                raise RuntimeError(f'YAML preflight: ESKF {key} topic {topics[key]} absent from bag')
        if topics['lidar_pose'] != ndt['ndt_process_pose_with_covariance_topic_name']:
            raise RuntimeError('YAML preflight: ESKF LiDAR pose topic does not match NDT output')
        if ndt['ekf_topic_name'] != topics['seed_odom']:
            raise RuntimeError('YAML preflight: NDT Seed topic does not match ESKF output')
    effective={'ndt':{'path':str(run/'ndt.yaml'),'sha256':hashlib.sha256((run/'ndt.yaml').read_bytes()).hexdigest()},
               'fusion':{'path':str(fusion_path),'sha256':hashlib.sha256(fusion_path.read_bytes()).hexdigest(),
                         'compiled_overlay_yaml_path':str(fusion_path)},
               'eskf':None if eskf is None else {'path':str(run/'eskf.yaml'),'sha256':hashlib.sha256((run/'eskf.yaml').read_bytes()).hexdigest()},
               'map':{'path':str(map_path),'sha256':hashlib.sha256(map_path.read_bytes()).hexdigest()},
               'bag_topics':topic_types,'required_topics_present':True,
               'play_topics':play_topics,
               'optional_topics_absent':sorted(t for t in OPTIONAL_REPLAY_TOPICS if t not in topic_types),
               'fusion_input_topics':fusion_inputs,
               'topic_types':{t:topic_types[t] for t in sorted(set(TOPICS)) if t in topic_types}}
    (run/'yaml_preflight.json').write_text(json.dumps(effective,indent=2))
    return effective

def main():
    a=argparse.ArgumentParser(); a.add_argument('backend',choices=['eskf']); a.add_argument('--duration',type=float,default=205.0); a.add_argument('--rate',type=float,default=1.0); a.add_argument('--tag',default='unified_gt'); args=a.parse_args()
    run=OUT/f'{args.backend}_ndt_omp_{args.tag}'
    if run.exists(): raise RuntimeError(f'refuse overwrite {run}')
    for n in ('ndt_profile','ros_home','ros_log'): (run/n).mkdir(parents=True,exist_ok=True)
    ndt=yaml.safe_load((SIM1_ROOT/'ndt_sim.yaml').read_text())
    assert ndt['registration_backend']=='ndt_omp' and not ndt['use_gpu_ndt']
    ndt['ekf_topic_name']='/localization/eskf/seed_odom' if args.backend=='eskf' else '/localization/pose_twist_fusion_filter/kinematic_state'
    (run/'ndt.yaml').write_text(yaml.safe_dump(ndt,sort_keys=False))
    if args.backend=='eskf':
        eskf=yaml.safe_load((SIM1_ROOT/'eskf_sim.yaml').read_text())
        pars=eskf['/**']['ros__parameters']; pars['research.export_lidar_matrices']=True
        pars['research.event_trace_path']=str(run/'events.csv'); pars['research.state_trace_path']=str(run/'states.csv')
        pars['research.seed_trace_path']=str(run/'seed_trace.csv')
        (run/'eskf.yaml').write_text(yaml.safe_dump(eskf,sort_keys=False))
    else:
        eskf=None
    effective_yaml=preflight_effective_yaml(run,ndt,eskf)
    gt_t,init_p,init_q,gt_start=gt_start_pose()
    windows=[(round((gt_start+lo)*1e9),round((gt_start+hi)*1e9))
             for lo,hi in WINDOWS_OFFSETS]
    (run/'capture_windows.txt').write_text(','.join(f'{lo}:{hi}' for lo,hi in windows)+'\n')
    init=dict(position=[float(x) for x in init_p],quaternion=[float(x) for x in init_q],gt_header=gt_t)
    (run/'initial_pose.json').write_text(json.dumps(init,indent=2))
    hashes={}
    for fp in (SIM1_ROOT/'ndt_sim.yaml',SIM1_ROOT/'lidar_fusion_sim.yaml',MAP):
        digest=hashlib.sha256()
        with fp.open('rb') as stream:
            for chunk in iter(lambda: stream.read(1<<20),b''): digest.update(chunk)
        hashes[str(fp)]=digest.hexdigest()
    (run/'manifest.json').write_text(json.dumps(dict(backend=args.backend,matcher='ndt_omp',bag=str(DATA),map=str(MAP),hashes=hashes,effective_yaml=effective_yaml,init=init,raw_topics=effective_yaml['play_topics'],optional_topics_absent=effective_yaml['optional_topics_absent'],record_topics=RECORD,duration=args.duration,gt_online=False,capture_header_windows_ns=windows,yaml_preflight='PASS before ROS node startup'),indent=2))
    env=os.environ.copy(); env.update(ROS_DOMAIN_ID='193',ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',ROS_HOME=str(run/'ros_home'),ROS_LOG_DIR=str(run/'ros_log'),GOMP_SPINCOUNT='100',OMP_NUM_THREADS='4')
    procs=[]
    def start(name,argv):
        f=(run/f'{name}.log').open('w'); p=subprocess.Popen(argv,env=env,stdout=f,stderr=subprocess.STDOUT,start_new_session=True); procs.append((p,f)); return p
    try:
        stack=start('stack',['ros2','launch',str(ROOT/'e1_capture.launch.py'),f'backend:={args.backend}',f'run_dir:={run}'])
        time.sleep(25)
        if stack.poll() is not None: raise RuntimeError('stack exited before playback')
        start('record',['ros2','bag','record','-s','mcap','-o',str(run/'output'),'--topics',*RECORD]); time.sleep(3)
        cmd=['ros2','bag','play',str(DATA),'--rate',str(args.rate),'--disable-keyboard-controls','--topics',*effective_yaml['play_topics']]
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
