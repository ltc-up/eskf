#!/usr/bin/env python3
"""Audit effective SIM-1 inputs before each FA12-R3 diagnostic replay."""
import argparse, hashlib, json, shlex, subprocess, sys
from pathlib import Path
import yaml

MAP_A=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
MAP_B=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa9_map_consistency_2026-12-16/full_validation/map_rois_preceding_lap_pcl/mapB_voxel08.pcd')
EXPECTED_A='7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054'
EXPECTED_B='07f39c4c55a47155bf7a2b06cd8fa5b42a5f2b9a5c43d8027506a09ba04f813c'

def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1<<20),b''):h.update(block)
    return h.hexdigest()

def audit(config, repo, r2, r3, arm):
    c=yaml.safe_load(config.read_text()); cmd=c['stack_command'][-1]
    sim=repo/'research/sim1'; fusion=yaml.safe_load((sim/'lidar_fusion_sim.yaml').read_text())
    ndt=yaml.safe_load((r3/'source_overlay/lidar_ndt/config/lidar_ndt_param.yaml').read_text())
    eskf=yaml.safe_load(Path(c['parameter_file']).read_text())['/**']['ros__parameters']
    gate=1796629460668958976 if arm=='B' else 9223372036854775807
    checks={
        'diagnostic_mode': c.get('experiment_mode')=='DIAGNOSTIC' and c.get('single_run_diagnostic') is True,
        'sim1_fusion_only': 'SIM-1/install_fusion/setup.bash' in cmd and 'lidar_fusion_undistorition_v1' not in cmd,
        'sim1_extrinsics': fusion.get('lidar_external')==[[2.123,0,.976,180,-90,0],[1.56,.13,1.03,-60,-90,0],[1.56,-.13,1.03,60,-90,0]],
        'instantaneous_scan': fusion.get('use_undistortion') is False and fusion.get('undistort_to_frame_end') is False,
        'ndt_native': ndt.get('registration_backend')=='ndt_omp' and ndt.get('resolution')==1.5 and ndt.get('leaf_size')==.8,
        'original_map_a_path': Path(ndt['pcd_path']).resolve()==MAP_A.resolve(),
        'map_b_gate': f'FA12R3_MAP_SWITCH_HEADER_NS={gate}' in cmd and f'FA12R3_MAP_B_PATH="{MAP_B}"' in cmd,
        'research_ndt_overlay': f'source {r3}/install/setup.bash' in cmd,
        'research_eskf_overlay': f'source {r2}/install/eskf_overlay/setup.bash' in cmd,
        'pose_interface': eskf['lidar']['atomic_input'] is False and eskf['topics']['lidar_pose']=='/localization/ndt_pose',
        'sim_clock_launch': 'use_sim_time' in (repo/'research/adaptive_ndt_20261210/fa12r2/support/sim1_closed_loop.launch.py').read_text(),
        'short_warmup_full_validation': c['pre_init_warmup_ns']==5_000_000_000 and c['record_window_end_ns']==1796629540669686016,
        'bag_identity': Path(c['bag_path']).exists() and (
            str(c['bag_path']).endswith('/closed_loop_input') or
            (str(c['bag_path']).endswith('/prepared_barrier_input') and
             Path(c.get('prepared_input_certificate','/nonexistent')).exists())),
        'map_a_sha': digest(MAP_A)==EXPECTED_A,
        'map_b_sha': digest(MAP_B)==EXPECTED_B,
    }
    prefix=cmd.split(' && export OMP_NUM_THREADS',1)[0]
    probe=subprocess.run(['bash','-lc',prefix+' && ros2 pkg prefix lidar_fusion_undistorition && ros2 pkg prefix lidar_ndt && ros2 pkg prefix eskf_localizer'],capture_output=True,text=True,timeout=45)
    resolved=probe.stdout.strip().splitlines()[-3:] if probe.returncode==0 else []
    checks['resolved_packages']=len(resolved)==3 and resolved[0].endswith('/SIM-1/install_fusion/lidar_fusion_undistorition') and resolved[1]==str(r3/'install/lidar_ndt') and resolved[2]==str(r2/'install/eskf_overlay/eskf_localizer')
    library=r3/'install/lidar_ndt/lib/liblidar_ndt.so'
    checks['ndt_library_exists']=library.exists()
    files=[config,sim/'lidar_fusion_sim.yaml',r3/'source_overlay/lidar_ndt/config/lidar_ndt_param.yaml',Path(c['parameter_file']),
           r3/'source_overlay/lidar_ndt/src/ndt_component_node.cpp',library,MAP_A,MAP_B]
    return dict(status='PASS' if all(checks.values()) else 'FAIL',arm=arm,checks=checks,package_prefixes=resolved,
                prefix_probe_stderr=probe.stderr[-2000:],sha256={str(p):digest(p) for p in files if p.exists()},
                runtime=dict(bag=c['bag_path'],ndt_map_a=str(MAP_A),ndt_map_b=str(MAP_B),switch_header_ns=gate,
                             input_window_ns=[c['record_window_start_ns'],c['record_window_end_ns']],
                             lidar_interface='PoseWithCovarianceStamped; differs from FA11 atomic LidarMatch quality path'))

def main():
    p=argparse.ArgumentParser()
    for name in ('config','repo','r2','r3','output'):p.add_argument('--'+name,type=Path,required=True)
    p.add_argument('--arm',choices=['A','B'],required=True);a=p.parse_args()
    a.output.mkdir(parents=True,exist_ok=False)
    result=audit(a.config,a.repo,a.r2,a.r3,a.arm)
    (a.output/'effective_configuration_audit.json').write_text(json.dumps(result,indent=2)+'\n')
    if result['status']!='PASS':
        print(json.dumps(result,indent=2));return 2
    command=[sys.executable,str(a.repo/'research/replay_test_runner/replay_test_runner.py'),str(a.config),
             '--output',str(a.output/'replay'),'--runs','1']
    (a.output/'run_command.json').write_text(json.dumps(command,indent=2)+'\n')
    # rosbag2_py deserialization needs custom SIM-1 ROS message packages in
    # this Python process, not only in the subsequently launched stack.
    prefix=yaml.safe_load(a.config.read_text())['stack_command'][-1].split(' && export OMP_NUM_THREADS',1)[0]
    return subprocess.call(['bash','-lc',prefix+' && '+shlex.join(command)])
if __name__=='__main__':sys.exit(main())
