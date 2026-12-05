"""Start only the CUDA-NDT component, leaving deskew to its own process."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _start_container(context):
    """Start the standalone NDT container, optionally under gdb for crash triage."""
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    debug = LaunchConfiguration("debug").perform(context).lower() == "true"
    config_file = LaunchConfiguration("config_file").perform(context)
    log_dir = LaunchConfiguration("log_dir").perform(context)
    publish_atomic_match = LaunchConfiguration(
        "publish_atomic_match").perform(context).lower() == "true"
    atomic_match_topic = LaunchConfiguration("atomic_match_topic").perform(context)
    prefix = "taskset -c 2-11,18-27"
    if debug:
        prefix += (
            " gdb --batch -ex 'set pagination off' -ex run "
            "-ex 'thread apply all bt full' --args"
        )

    ndt_container = ComposableNodeContainer(
        name="lidar_ndt_container",
        namespace="",
        package="rclcpp_components",
        executable="component_container_mt",
        composable_node_descriptions=[
            ComposableNode(
                package="lidar_ndt",
                plugin="NDTComponent",
                name="ndt_node",
                parameters=[{
                    "use_sim_time": use_sim_time,
                    "config_file": config_file,
                    "log_dir": log_dir,
                    "publish_atomic_match": publish_atomic_match,
                    "atomic_match_topic": atomic_match_topic,
                }],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        ],
        additional_env={"GOMP_SPINCOUNT": "100"},
        output="screen",
        prefix=prefix,
    )

    return [ndt_container]


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("lidar_ndt"), "config", "lidar_ndt_param.yaml")
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
                description="Use /clock during bag replay",
            ),
            DeclareLaunchArgument(
                "debug",
                default_value="false",
                description="Run the component container under gdb for crash triage",
            ),
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument("log_dir", default_value="/tmp/lidar_ndt"),
            DeclareLaunchArgument("publish_atomic_match", default_value="true"),
            DeclareLaunchArgument(
                "atomic_match_topic", default_value="/localization/lidar_match"),
            OpaqueFunction(function=_start_container),
        ]
    )
