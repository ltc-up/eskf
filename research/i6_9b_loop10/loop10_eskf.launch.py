"""Loop10 ESKF short replay, using the frozen I5 runtime topology."""
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    ndt_config = LaunchConfiguration('ndt_config')
    eskf_config = LaunchConfiguration('eskf_config')
    deskew_config = LaunchConfiguration('deskew_config')
    ndt_log_dir = LaunchConfiguration('ndt_log_dir')
    global_init_config = LaunchConfiguration('global_init_config')
    start_global_init = LaunchConfiguration('start_global_init')
    eskf_namespace = LaunchConfiguration('eskf_namespace')
    urdf = os.path.join(get_package_share_directory('a2rl_launch'), 'urdf', 'a2rl_race.urdf.xacro')
    robot_description = Command(['xacro ', urdf])
    vn_yaml = PathJoinSubstitution([FindPackageShare('vectornav'), 'config', 'vn_sensor_msgs_sim.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('ndt_config'),
        DeclareLaunchArgument('eskf_config'),
        DeclareLaunchArgument('deskew_config'),
        DeclareLaunchArgument('ndt_log_dir'),
        DeclareLaunchArgument('global_init_config', default_value=
                              '/home/ltc/flyagle/auto-eagle/src/a2rl_localization/global_init/config/global_init_param.yaml'),
        DeclareLaunchArgument('start_global_init', default_value='true'),
        DeclareLaunchArgument('eskf_namespace', default_value='eskf_i6'),
        Node(package='eskf_localizer', executable='eskf_node', namespace=eskf_namespace, name='eskf_localizer',
             parameters=[eskf_config, {'use_sim_time': use_sim_time}], output='screen'),
        Node(package='a2rl_ahrs', executable='ahrs_node', name='ahrs_node',
             parameters=[{'use_sim_time': use_sim_time}], output='screen'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}], output='screen'),
        Node(package='vectornav', executable='vn_sensor_msgs_node', name='vn_sensor_msgs',
             parameters=[vn_yaml, {'use_sim_time': use_sim_time}], output='screen'),
        Node(package='global_init', executable='global_init', name='global_init_node',
             condition=IfCondition(start_global_init),
             parameters=[{'use_sim_time': use_sim_time,
                          'config_file': global_init_config}], output='screen'),
        ComposableNodeContainer(name='loop10_lidar_container', namespace='', package='rclcpp_components',
             executable='component_container_mt', output='screen', composable_node_descriptions=[
                 ComposableNode(package='lidar_ndt', plugin='NDTComponent', name='lidar_ndt',
                     parameters=[{'config_file': ndt_config, 'log_dir': ndt_log_dir,
                                  'use_sim_time': use_sim_time}])]),
        Node(package='lidar_deskew', executable='lidar_deskew_node', name='lidar_deskew',
             parameters=[deskew_config, {'use_sim_time': use_sim_time}], output='screen'),
        # The node looks up base_link TF during construction; let the robot
        # state publisher announce its description before starting it.
        TimerAction(period=1.0, actions=[
            Node(package='lidar_deskew', executable='lidar_pose_estimation_node', name='lidar_pose_estimation',
                 parameters=[deskew_config, {'use_sim_time': use_sim_time}], output='screen')]),
        Node(package='base_observer', executable='base_observer_node', name='base_observer_node',
             parameters=[{'use_ekf': True, 'use_ins': False, 'use_sim': False,
                          'use_eskf_posterior_velocity': True,
                          'use_sim_time': use_sim_time}], output='screen'),
    ])
