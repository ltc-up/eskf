"""FA10 research control: production EKF with NDT fusion disabled.

Uses the production binary and unchanged parameter file; only the research
launch selection of the existing `use_ndt` runtime mode differs.
"""
from pathlib import Path
from launch import LaunchDescription
from launch_ros.actions import Node

RESEARCH = Path('/home/ltc/flyagle/eskf_localizer-fa8/research/sim1')

def generate_launch_description():
    return LaunchDescription([
        Node(package='a2rl_ahrs', executable='ahrs_node', name='a2rl_ahrs',
             parameters=[{'use_sim_time': True}],
             remappings=[('/vectornav/raw/imu', '/flyeagle/vectornav/raw/imu'),
                         ('/vectornav/raw/attitude', '/flyeagle/vectornav/raw/attitude'),
                         ('/sensor/bosch/imu', '/sensor/bosch/imu')], output='screen'),
        Node(package='ekf_converter', executable='ekf_converter', name='ekf_converter',
             parameters=[{'use_sim_time': True}],
             remappings=[('/vectornav/raw/imu', '/flyeagle/vectornav/raw/imu'),
                         ('/vectornav/raw/attitude', '/flyeagle/vectornav/raw/attitude'),
                         ('/vectornav/raw/gps', '/flyeagle/vectornav/raw/gps'),
                         ('/vectornav/raw/gps2', '/flyeagle/vectornav/raw/gps2'),
                         ('/a2rl_localization/ahrs', '/a2rl_localization/ahrs')], output='screen'),
        Node(package='ekf_localizer', executable='ekf_localizer', name='ekf_localizer',
             parameters=[str(RESEARCH / 'ekf_production_params.yaml'),
                         {'use_sim_time': True, 'use_ndt': 0, 'use_gps': 0, 'use_lio': 0}],
             remappings=[('initialpose', '/initialpose3d'), ('trigger_node_srv', '/trigger_node'),
                         ('in_twist_with_covariance', '/localization/twist_estimator/twist_from_ins'),
                         ('in_pose_with_covariance', '/localization/pose_estimator/pose_from_gps'),
                         ('ekf_odom', '/localization/pose_twist_fusion_filter/kinematic_state')],
             output='screen'),
    ])
