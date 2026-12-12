"""SIM-1 isolated NDT-OMP frontend with either production EKF or external ESKF.

The only online absolute position input is the one-time /initialpose3d message.
GT is never subscribed by this launch. /clock and /tf_static are supplied by the bag.
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

ROOT = Path(__file__).resolve().parent
SIM1_ROOT = ROOT.parent / 'sim1'


def stack(context):
    backend = LaunchConfiguration('backend').perform(context)
    run_dir = Path(LaunchConfiguration('run_dir').perform(context))
    if backend not in ('ekf', 'eskf'):
        raise ValueError(backend)
    shared = [
        Node(package='lidar_fusion_undistorition', executable='lidar_fusion_undistorition_node',
             name='lidar_fusion_undis_node', parameters=[{'use_sim_time': True}], output='screen'),
        ComposableNodeContainer(name='sim1_lidar_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[ComposableNode(
                package='lidar_ndt', plugin='NDTComponent', name='lidar_ndt',
                parameters=[{'config_file': str(run_dir / 'ndt.yaml'),
                    'log_dir': str(run_dir / 'ndt_profile'), 'use_sim_time': True,
                    'publish_atomic_match': True, 'atomic_match_topic': '/localization/lidar_match',
                    'research_capture_enabled': True,
                    'research_capture_directory': str(run_dir / 'capture'),
                    'research_capture_translation_m': 0.000001,
                    'research_capture_rotation_rad': 0.000001,
                    'research_capture_pretrigger_s': 0.0,
                    'research_capture_posttrigger_s': 0.0,
                    'research_capture_header_windows': (run_dir / 'capture_windows.txt').read_text().strip()}],
                extra_arguments=[{'use_intra_process_comms': True}])]),
    ]
    if backend == 'eskf':
        # The NDT deskew/fusion component consumes this AHRS stream even when
        # the pose estimator is ESKF. The previous research launch started
        # the converter only for the production EKF backend, leaving all ESKF
        # captures without LiDAR inputs (NO_RX) and invalidating outage/recovery
        # and frozen Source capture experiments.
        shared += [
            Node(package='a2rl_ahrs', executable='ahrs_node', name='a2rl_ahrs',
                 parameters=[{'use_sim_time': True}],
                 remappings=[('/vectornav/raw/imu','/flyeagle/vectornav/raw/imu'),
                             ('/vectornav/raw/attitude','/flyeagle/vectornav/raw/attitude')],
                 output='screen'),
            Node(package='eskf_localizer', executable='eskf_node', name='eskf_localizer',
                 parameters=[str(run_dir / 'eskf.yaml'), {'use_sim_time': True}], output='screen')]
    else:
        shared += [
            Node(package='a2rl_ahrs', executable='ahrs_node', name='a2rl_ahrs',
                 parameters=[{'use_sim_time': True}],
                 remappings=[('/vectornav/raw/imu','/flyeagle/vectornav/raw/imu'),
                             ('/vectornav/raw/attitude','/flyeagle/vectornav/raw/attitude')], output='screen'),
            Node(package='ekf_converter', executable='ekf_converter', name='ekf_converter',
                 parameters=[{'use_sim_time': True}],
                 remappings=[('/vectornav/raw/imu','/flyeagle/vectornav/raw/imu'),
                             ('/vectornav/raw/attitude','/flyeagle/vectornav/raw/attitude'),
                             ('/vectornav/raw/gps','/flyeagle/vectornav/raw/gps'),
                             ('/vectornav/raw/gps2','/flyeagle/vectornav/raw/gps2')], output='screen'),
            Node(package='ekf_localizer', executable='ekf_localizer', name='ekf_localizer',
                 parameters=[str(SIM1_ROOT / 'ekf_production_params.yaml'),
                             {'use_sim_time': True, 'use_ndt': 1, 'use_gps': 0, 'use_lio': 0}],
                 remappings=[('initialpose','/initialpose3d'),
                             ('trigger_node_srv','/trigger_node'),
                             ('in_twist_with_covariance','/localization/twist_estimator/twist_from_ins'),
                             ('in_pose_with_covariance','/localization/pose_estimator/pose_from_gps'),
                             ('ekf_odom','/localization/pose_twist_fusion_filter/kinematic_state')],
                 output='screen'),
        ]
    return shared


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('backend'), DeclareLaunchArgument('run_dir'),
        OpaqueFunction(function=stack),
    ])
