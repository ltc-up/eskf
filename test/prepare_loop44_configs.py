"""Create isolated loop44 configs from installed production defaults."""
import argparse
import os
from pathlib import Path


def replace_once(path: Path, old: str, new: str) -> None:
    contents = path.read_text()
    if old not in contents:
        raise RuntimeError(f'expected config value not found in {path}: {old}')
    path.write_text(contents.replace(old, new, 1))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument('output_dir', type=Path)
    parser.add_argument('--map', default='/home/ltc/flyagle/data/map_data/map_0105_voxel_fix.pcd')
    args = parser.parse_args()
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    workspace = Path(os.environ.get('WORKSPACE', Path(__file__).resolve().parents[4]))

    ndt_src = workspace / 'src/a2rl_localization/lidar_ndt/config/lidar_ndt_param.yaml'
    eskf_src = workspace / 'src/a2rl_localization/eskf_localizer/config/loop44_0105_eskf.yaml'
    deskew_src = workspace / 'src/a2rl_localization/lidar_deskew/config/params.yaml'

    ndt = out / 'lidar_ndt_loop44.yaml'
    eskf = out / 'eskf_loop44.yaml'
    deskew = out / 'lidar_deskew_loop44.yaml'
    ndt.write_text(ndt_src.read_text())
    eskf.write_text(eskf_src.read_text())
    deskew.write_text(deskew_src.read_text())
    replace_once(ndt, 'pcd_path: "/home/a2rl/map_261016.pcd"', f'pcd_path: "{args.map}"')
    replace_once(ndt, 'enable_profiling: false', 'enable_profiling: true')
    replace_once(ndt, 'ekf_topic_name: "/localization/pose_twist_fusion_filter/kinematic_state"',
                 'ekf_topic_name: "/localization/pose_twist_fusion_filter/kinematic_state"\ncausal_seed_max_age_s: 0.1')
    # GICP lives on ndt_test, outside the ESKF worktree. This adds its backend
    # selection only to the generated test config; production defaults stay NDT.
    with ndt.open('a') as stream:
        stream.write('''\n# Isolated Phase I2 backend copied from ndt_test small_gicp defaults.\nregistration_backend: small_gicp\nsmall_gicp:\n  num_threads: 2\n  parallelism: omp\n  covariance_knn: 20\n  max_iterations: 50\n  max_correspondence_distance: 4.0\n  translation_epsilon: 0.001\n  rotation_epsilon: 0.0017453292519943296\n  source_voxel: 0.0\n  target_voxel: 0.0\n  max_source_points: 100000\n  max_target_points: 500000\n''')
    print(f'ndt_config: {ndt}')
    print(f'eskf_config: {eskf}')
    print(f'deskew_config: {deskew}')


if __name__ == '__main__':
    main()
