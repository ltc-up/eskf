#!/usr/bin/env python3
"""Replay archived raw sensor and atomic match events into ESKF without a LiDAR frontend."""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml

DEFAULT_ARCHIVE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-5B')
SOURCE = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/eskf_ndt_omp_full2/output')
ROOT = Path(__file__).resolve().parents[2]
INPUTS = ['/clock', '/initialpose3d', '/sensor/bosch/imu', '/sensor/kistler/measurement', '/sensor/kistler/status',
          '/vehicle/eav26_bsu/wheels_speed', '/localization/lidar_match']
OUTPUTS = ['/clock', '/localization/pose_twist_fusion_filter/kinematic_state',
           '/localization/eskf/seed_odom', '/localization/eskf/lidar_observation',
           '/localization/eskf/prediction', '/eskf_state', '/diagnostics']


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--duration', type=float, default=120.)
    parser.add_argument('--tag', default='baseline')
    parser.add_argument('--ablation', choices=['off', 'attitude_only', 'xyz_yaw', 'no_update'], default='off')
    parser.add_argument('--static-start-s', type=float, default=280.)
    parser.add_argument('--static-end-s', type=float, default=450.)
    parser.add_argument('--no-event-trace', action='store_true')
    parser.add_argument('--export-lidar-matrices', action='store_true',
                        help='export prior P, H and S in each LiDAR observation diagnostic')
    parser.add_argument('--archive', type=Path, default=DEFAULT_ARCHIVE)
    parser.add_argument('--overlay', type=Path)
    parser.add_argument('--source', type=Path, help='override the default recorded MCAP input directory')
    parser.add_argument('--attitude-stddev-deg', type=float, nargs=3, metavar=('ROLL','PITCH','YAW'))
    parser.add_argument('--reliability-first-low-speed', action='store_true')
    parser.add_argument('--kistler-vx-r', type=float, default=0.26)
    parser.add_argument('--kistler-vy-r', type=float, default=0.26)
    parser.add_argument('--config', type=Path, default=ROOT / 'research/sim1/eskf_sim.yaml')
    args = parser.parse_args()
    source = args.source.resolve() if args.source else SOURCE
    archive = args.archive.resolve()
    overlay = args.overlay.resolve() if args.overlay else archive / 'install/eskf_localizer'
    if not (source / 'metadata.yaml').is_file() or not overlay.is_dir():
        raise SystemExit('input MCAP or external ESKF overlay unavailable')
    run = archive / 'replays' / args.tag
    if run.exists():
        raise SystemExit(f'refuse overwrite: {run}')
    run.mkdir(parents=True)
    (run / 'ros_home').mkdir()
    (run / 'ros_log').mkdir()
    cfg = yaml.safe_load(args.config.read_text())
    params = cfg['/**']['ros__parameters']
    params['kistler.axis_variance_m2s2'] = [args.kistler_vx_r, args.kistler_vy_r]
    params['kistler.reliability_first_low_speed'] = args.reliability_first_low_speed
    if args.attitude_stddev_deg:
        if any(not (x > 0.) for x in args.attitude_stddev_deg):
            raise SystemExit('attitude standard deviations must be positive')
        params['lidar']['attitude_stddev_deg'] = args.attitude_stddev_deg
    params['research.event_trace_path'] = '' if args.no_event_trace else str(run / 'event_trace.csv')
    params['research.event_trace_start_ns'] = 0
    # Keep logging later triggers too: a replay after the analysis window can
    # revise a previously committed Header decision inside that window.
    params['research.event_trace_end_ns'] = 0
    params['research.static_lidar_ablation'] = args.ablation
    params['research.static_lidar_start_ns'] = 0
    params['research.static_lidar_end_ns'] = 0
    params['research.state_trace_path'] = str(run / 'state_trace.csv')
    params['research.kistler_gain_path'] = str(run / 'kistler_gain.csv')
    params['research.lidar_header_yaw_path'] = str(run / 'lidar_header_yaw.csv')
    params['research.export_lidar_matrices'] = args.export_lidar_matrices
    if args.ablation in ('attitude_only', 'xyz_yaw'):
        params['lidar']['enable_subspace'] = True
    (run / 'eskf_config.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
    metadata = yaml.safe_load((source / 'metadata.yaml').read_text())['rosbag2_bagfile_information']
    start_ns = int(metadata['starting_time']['nanoseconds_since_epoch'])
    end_ns = start_ns + int(args.duration * 1e9)
    manifest = {'source_mcap': str(source),
                'source_git_head': subprocess.check_output(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'], text=True).strip(),
                'overlay': str(overlay), 'config': str(args.config),
                'rate': args.rate, 'kistler_R': [args.kistler_vx_r, args.kistler_vy_r], 'reliability_first_low_speed': args.reliability_first_low_speed, 'event_trace': not args.no_event_trace,
                'export_lidar_matrices': args.export_lidar_matrices, 'ablation': args.ablation,
                'static_window_s': [args.static_start_s, args.static_end_s],
                'source_log_start_ns': start_ns, 'source_log_end_ns': end_ns,
                'input_topics': INPUTS, 'output_topics': OUTPUTS,
                'semantics': 'Fixed recorded LidarMatch and raw sensor inputs; no frontend, no Seed feedback.'}
    (run / 'manifest.yaml').write_text(yaml.safe_dump(manifest, sort_keys=False))
    env = os.environ.copy()
    env.update({'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '173'),
                'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST',
                'ROS_HOME': str(run / 'ros_home'), 'ROS_LOG_DIR': str(run / 'ros_log')})
    procs = []

    def start(name, argv):
        log = (run / f'{name}.log').open('w')
        proc = subprocess.Popen(argv, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        procs.append((name, proc, log))
        return proc

    def stop():
        for _, proc, _ in reversed(procs):
            if proc.poll() is None:
                try: os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError: pass
        for _, proc, log in reversed(procs):
            try: proc.wait(timeout=15)
            except subprocess.TimeoutExpired:
                try: os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError: pass
                proc.wait(timeout=5)
            log.close()

    try:
        node = start('eskf', ['ros2', 'run', 'eskf_localizer', 'eskf_node', '--ros-args',
                              '--params-file', str(run / 'eskf_config.yaml'), '-p', 'use_sim_time:=true'])
        time.sleep(2)
        prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'eskf_localizer'], env=env,
                                text=True, capture_output=True, check=True, timeout=10).stdout.strip()
        (run / 'resolved_prefix.txt').write_text(prefix + '\n')
        if Path(prefix).resolve() != overlay.resolve():
            raise RuntimeError(f'incorrect ESKF overlay: {prefix}')
        recorder = start('recorder', ['ros2', 'bag', 'record', '-s', 'mcap', '-o',
                                      str(run / 'ros_outputs'), '--topics', *OUTPUTS])
        time.sleep(2)
        player = start('player', ['ros2', 'bag', 'play', str(source), '--rate', str(args.rate),
                                  '--disable-keyboard-controls', '--playback-until-nsec', str(end_ns),
                                  '--topics', *INPUTS])
        deadline = time.time() + 45
        while time.time() < deadline:
            if 'ESKF_INITIALIZED' in (run / 'eskf.log').read_text(errors='replace'):
                break
            if player.poll() is not None or node.poll() is not None:
                raise RuntimeError('player or ESKF exited before recorded initialization')
            time.sleep(.2)
        else:
            raise RuntimeError('recorded initialpose did not initialize ESKF')
        call = subprocess.run(['ros2', 'service', 'call', '/trigger_node', 'std_srvs/srv/SetBool',
                               '{data: true}'], env=env, text=True, capture_output=True, timeout=15)
        (run / 'activation.log').write_text(call.stdout + call.stderr)
        if call.returncode:
            raise RuntimeError('activation service failed')
        while player.poll() is None:
            if node.poll() is not None or recorder.poll() is not None:
                raise RuntimeError('ESKF or recorder exited before player')
            time.sleep(1)
        if player.returncode:
            raise RuntimeError(f'player exited {player.returncode}')
        time.sleep(3)
        (run / 'COMPLETE').write_text(f'completed {args.duration}s recorded-log prefix at rate {args.rate}\n')
    except BaseException as exc:
        (run / 'FAILED').write_text(f'{type(exc).__name__}: {exc}\n')
        raise
    finally:
        stop()


if __name__ == '__main__':
    main()
