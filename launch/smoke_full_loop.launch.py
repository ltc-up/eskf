"""Isolated full-loop launch for replaying a raw sensor bag.

This launch never starts the old EKF/converter and does not replay bag outputs.
The caller supplies test YAML files explicitly because the legacy NDT packages
compile their production YAML path into the binary by default.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import ComposableNodeContainer
from ament_index_python.packages import get_package_share_directory
from launch.substitutions import Command
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    ndt_config = LaunchConfiguration('ndt_config')
    eskf_config = LaunchConfiguration('eskf_config')
    deskew_config = LaunchConfiguration('deskew_config')
    ndt_log_dir = LaunchConfiguration('ndt_log_dir')
    urdf = os.path.join(get_package_share_directory('a2rl_launch'), 'urdf', 'a2rl_race.urdf.xacro')
    robot_description = Command(['xacro ', urdf])
    return LaunchDescription([
        DeclareLaunchArgument('ndt_config'),
        DeclareLaunchArgument('eskf_config'),
        DeclareLaunchArgument('deskew_config'),
        DeclareLaunchArgument('ndt_log_dir'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('global_init_prefix', default_value=''),
        Node(package='eskf_localizer', executable='eskf_node', namespace='eskf_i2', name='eskf_localizer',
             parameters=[eskf_config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        # Recompute AHRS from raw VectorNav/Bosch inputs. The historical
        # /a2rl_localization/ahrs bag output is intentionally not replayed.
        Node(package='a2rl_ahrs', executable='ahrs_node', name='ahrs_node',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        # The production VectorNav converter resolves its pose child frame
        # through the vehicle's static URDF tree. Publish that tree first.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', parameters=[{'robot_description': robot_description,
                                                        'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        # Follow the normal production bringup: VectorNav and its standard
        # vn_sensor_msgs component publish the converted GNSS/INS interfaces.
        IncludeLaunchDescription(PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('vectornav'), 'launch', 'vectornav.launch.py']))),
        Node(package='global_init', executable='global_init', name='global_init_node',
             parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
             prefix=LaunchConfiguration('global_init_prefix'), output='screen'),
        ComposableNodeContainer(
            name='eskf_loop_lidar_container', namespace='', package='rclcpp_components',
            executable='component_container_mt', output='screen',
            composable_node_descriptions=[ComposableNode(
                package='lidar_ndt', plugin='NDTComponent', name='lidar_ndt',
                parameters=[{'config_file': ndt_config,
                             'log_dir': ndt_log_dir,
                             'use_sim_time': LaunchConfiguration('use_sim_time')}])]),
        Node(package='lidar_deskew', executable='lidar_deskew_node', name='lidar_deskew',
             parameters=[deskew_config, {'use_sim_time': LaunchConfiguration('use_sim_time')}],
             output='screen'),
        Node(package='base_observer', executable='base_observer_node', name='base_observer',
             parameters=[{'use_ekf': True, 'use_ins': False, 'use_sim': False,
                          'use_sim_time': LaunchConfiguration('use_sim_time')}], output='screen'),
    ])
