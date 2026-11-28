from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    config = str(Path(get_package_share_directory('eskf_localizer')) / 'config' /
                 'eskf_localizer.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        DeclareLaunchArgument('namespace', default_value='eskf_test'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        Node(package='eskf_localizer', executable='eskf_node', name='eskf_localizer',
             namespace=LaunchConfiguration('namespace'), output='screen',
             parameters=[LaunchConfiguration('config_file'),
                         {'use_sim_time': LaunchConfiguration('use_sim_time')}])
    ])
