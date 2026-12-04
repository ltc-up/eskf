#!/usr/bin/env python3
"""One real 1x Loop10 ROS closure with a dedicated MCAP output recording.

Run after sourcing the formal workspace and a Release overlay containing the
ESKF and Observer. No input bag or map is copied or rewritten.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time


ROOT = Path('/home/ltc/flyagle/auto-eagle')
PKG = ROOT / 'src/a2rl_localization/eskf_localizer'
BAG = Path('/media/ltc/T7/loop10_loc')
FROZEN = PKG / 'research/i6_9b_loop10/runs/B_gps_off_0_600_map1224/config'
# Recorded production EKF map/base_link pose at Loop10 bag offset 350.006 s.
# Header is set separately from the live /clock when published: the recorded
# EKF Header is historical and would fail ESKF's 5 s initialization gate.
EKF_POSE_350 = dict(
    position=dict(x=0.3538441491027241, y=-131.83216765238288,
                  z=-1.9536643900068908),
    orientation=dict(x=-0.018566056537412376, y=0.003094461037288638,
                     z=0.0727253759803665, w=0.99717438070984),
)
EKF_POSE_COV_350 = [
    0.0002886711747418676, 4.2101218855614453e-05, 0, 0, 0,
    2.7728091109508672e-16,
    4.2101218855614406e-05, 7.757751175635646e-06, 0, 0, 0,
    -1.8907706449210307e-15,
    0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0,
    0, 0, 0, 0, 0, 0,
    2.7728091109508643e-16, -1.8907706449210315e-15, 0, 0, 0,
    2.3562131493175783e-05,
]
TOPICS = [
    '/clock', '/initialpose3d', '/localization/pose_twist_fusion_filter/kinematic_state',
    '/localization/ndt_pose', '/localization/eskf/prediction',
    '/localization/lidar_match', '/localization/eskf/lidar_observation',
    '/localization/twist_estimator/twist_from_ins', '/eskf_state', '/diagnostics',
    '/flyeagle/a2rl/observer/ego_state', '/flyeagle/a2rl/observer/ego_loc',
    '/flyeagle/a2rl/planner/reference_s_distance',
    '/localization/ndt_score', '/localization/ndt_matching_time',
    '/sensor/bosch/imu', '/vectornav/raw/imu', '/sensor/kistler/measurement',
    '/sensor/kistler/status', '/vehicle/eav26_bsu/wheels_speed',
    '/vectornav/raw/gps', '/vectornav/raw/ins',
]
INPUT_TOPICS = [
    '/vectornav/raw/attitude', '/vectornav/raw/common', '/vectornav/raw/gps',
    '/vectornav/raw/gps2', '/vectornav/raw/imu', '/vectornav/raw/ins',
    '/sensor/bosch/imu', '/sensor/kistler/measurement', '/sensor/kistler/status',
    '/sensor/lidar_front/points', '/sensor/lidar_left/points',
    '/sensor/lidar_right/points', '/vehicle/eav26_bsu/wheels_speed',
]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', required=True, type=Path)
    parser.add_argument('--start', type=float, default=350.0)
    parser.add_argument('--duration', type=float, default=600.0)
    parser.add_argument('--eskf-config', required=True, type=Path)
    parser.add_argument('--ndt-config', type=Path, default=FROZEN / 'ndt.yaml')
    parser.add_argument('--atomic-input', action='store_true',
                        help='publish and fuse the atomic I8-P2 LiDAR match message')
    parser.add_argument('--initial-pose-offset', type=float, default=350.0,
                        help='bag offset of the recorded EKF pose; currently only 350 s is archived')
    args = parser.parse_args()
    if args.initial_pose_offset != 350.0 or abs(args.start - 350.0) > 1.0:
        raise SystemExit('the archived EKF initial pose is valid only near bag offset 350 s')
    out = args.out
    if out.exists():
        raise SystemExit(f'refusing to overwrite {out}')
    out.mkdir(parents=True)
    (out / 'ndt_profile').mkdir()
    shutil.copy2(args.eskf_config, out / 'eskf_config.yaml')
    shutil.copy2(args.ndt_config, out / 'ndt_config.yaml')
    shutil.copy2(FROZEN / 'deskew.yaml', out / 'deskew_config.yaml')
    map_path = Path('/home/ltc/flyagle/data/map_data/map_1224.pcd')
    with map_path.open('rb') as stream:
        map_sha256 = hashlib.file_digest(stream, 'sha256').hexdigest()
    prefix_env = os.environ.get('AMENT_PREFIX_PATH', '')
    (out / 'run_manifest.json').write_text(json.dumps({
        'input_bag': str(BAG), 'start_offset_s': args.start,
        'duration_s': args.duration, 'initial_pose_offset_s': args.initial_pose_offset,
        'atomic_input': args.atomic_input,
        'eskf_config': str(args.eskf_config.resolve()),
        'ndt_config': str(args.ndt_config.resolve()),
        'deskew_config': str((FROZEN / 'deskew.yaml').resolve()),
        'input_topics': INPUT_TOPICS, 'recorded_topics': TOPICS,
        'ros_domain_id': '1', 'rmw_implementation': 'rmw_cyclonedds_cpp',
        'ros_automatic_discovery_range': 'LOCALHOST',
        'map': str(map_path), 'map_sha256': map_sha256,
        'ament_prefix_path': prefix_env.split(os.pathsep),
        'source_revision': subprocess.run(
            ['git', '-C', str(PKG), 'rev-parse', 'HEAD'], text=True,
            capture_output=True, check=False).stdout.strip() or 'uncommitted-copy',
    }, indent=2) + '\n')
    env = os.environ.copy()
    # This replay graph is entirely local. Restrict DDS discovery to localhost
    # so a transient vehicle-network interface loss cannot stall replay ACKs.
    env.update(ROS_DOMAIN_ID='1', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
               ROS_HOME=str(out / 'ros_home'), ROS_LOG_DIR=str(out / 'ros_log'),
               GOMP_SPINCOUNT='100')
    Path(env['ROS_HOME']).mkdir()
    Path(env['ROS_LOG_DIR']).mkdir()
    processes = []

    def start(name, command):
        log = (out / f'{name}.log').open('w')
        proc = subprocess.Popen(command, env=env, stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((name, proc, log))
        return proc

    def stop_all():
        for _, proc, _ in reversed(processes):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for _, proc, log in reversed(processes):
            try:
                proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=5)
            log.close()

    def service(command, label):
        result = subprocess.run(command, env=env, text=True, capture_output=True,
                                timeout=15)
        (out / f'{label}.log').write_text(result.stdout + result.stderr)
        if result.returncode or not re.search(r'success[=:]\s*true', result.stdout, re.I):
            raise RuntimeError(f'{label} failed: {result.stdout} {result.stderr}')

    def publish_ekf_initial_pose():
        clock = subprocess.run(
            ['ros2', 'topic', 'echo', '--once', '/clock', '--field', 'clock'],
            env=env, text=True, capture_output=True, timeout=15, check=True)
        stamp = re.search(r'sec:\s*(\d+)\s+nanosec:\s*(\d+)', clock.stdout)
        if not stamp:
            raise RuntimeError(f'could not read playback /clock: {clock.stdout}')
        sec, nanosec = map(int, stamp.groups())
        pose = EKF_POSE_350
        message = ("{header: {stamp: {sec: %d, nanosec: %d}, frame_id: map}, "
                   "pose: {pose: {position: {x: %.17g, y: %.17g, z: %.17g}, "
                   "orientation: {x: %.17g, y: %.17g, z: %.17g, w: %.17g}}, "
                   "covariance: %s}}") % (
            sec, nanosec, *pose['position'].values(), *pose['orientation'].values(),
            EKF_POSE_COV_350)
        result = subprocess.run(
            ['ros2', 'topic', 'pub', '--once', '--qos-durability', 'transient_local',
             '--max-wait-time-secs', '5', '--keep-alive', '1', '/initialpose3d',
             'geometry_msgs/msg/PoseWithCovarianceStamped', message],
            env=env, text=True, capture_output=True, timeout=15)
        (out / 'manual_initial_pose.log').write_text(
            f'bag_offset=350.006216299\nclock={sec}.{nanosec:09d}\n'
            f'pose={message}\n{result.stdout}{result.stderr}')
        if result.returncode:
            raise RuntimeError(f'ros2 topic pub failed: {result.stderr}')

    try:
        stack = start('stack', [
            'ros2', 'launch', str(PKG / 'research/i6_9b_loop10/loop10_eskf.launch.py'),
            f'ndt_config:={args.ndt_config}',
            f'eskf_config:={args.eskf_config}',
            f'deskew_config:={FROZEN / "deskew.yaml"}',
            'start_global_init:=false',
            f'publish_atomic_match:={str(args.atomic_input).lower()}',
            'atomic_match_topic:=/localization/lidar_match',
            f'ndt_log_dir:={out / "ndt_profile"}',
            'eskf_namespace:=/', 'use_sim_time:=true',
        ])
        for _ in range(120):
            if 'LocalMapManager started' in (out / 'stack.log').read_text(errors='replace'):
                break
            if stack.poll() is not None:
                raise RuntimeError('stack exited before map readiness')
            time.sleep(1)
        else:
            raise RuntimeError('map readiness timed out')
        time.sleep(3)
        recorder = start('record', [
            'ros2', 'bag', 'record', '-s', 'mcap', '-o', str(out / 'ros_outputs'),
            '--topics', *TOPICS,
        ])
        time.sleep(3)
        if recorder.poll() is not None:
            raise RuntimeError('recorder exited before playback')
        player = start('play', [
            'ros2', 'bag', 'play', str(BAG), '--start-offset', str(args.start),
            '--playback-duration', str(args.duration), '--rate', '1', '--clock', '200',
            '--disable-keyboard-controls',
            '--topics', *INPUT_TOPICS,
        ])
        time.sleep(2)
        publish_ekf_initial_pose()
        for _ in range(240):
            current_log = (out / 'stack.log').read_text(errors='replace')
            if 'ESKF_INITIALIZED stamp_ns=' in current_log:
                service(['ros2', 'service', 'call', '/trigger_node',
                         'std_srvs/srv/SetBool', '{data: true}'], 'activation')
                break
            if player.poll() is not None:
                raise RuntimeError('playback ended before ESKF initialization')
            time.sleep(0.5)
        else:
            raise RuntimeError('ESKF initialization timed out')
        print(f'activated: {out}', flush=True)
        while player.poll() is None:
            if stack.poll() is not None or recorder.poll() is not None:
                raise RuntimeError('stack or recorder exited during playback')
            time.sleep(5)
        if player.returncode != 0:
            raise RuntimeError(f'playback exit {player.returncode}')
        time.sleep(2)
        (out / 'COMPLETE').write_text(f'start={args.start}\nduration={args.duration}\n')
        print(f'completed: {out}', flush=True)
    except BaseException as error:
        (out / 'FAILED').write_text(str(error) + '\n')
        raise
    finally:
        stop_all()


if __name__ == '__main__':
    main()
