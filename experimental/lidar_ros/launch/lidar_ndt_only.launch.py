"""Start only the CUDA-NDT component, leaving deskew to its own process."""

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
                parameters=[{"use_sim_time": use_sim_time}],
                extra_arguments=[{"use_intra_process_comms": True}],
            )
        ],
        additional_env={"GOMP_SPINCOUNT": "100"},
        output="screen",
        prefix=prefix,
    )

    return [ndt_container]


def generate_launch_description():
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
            OpaqueFunction(function=_start_container),
        ]
    )
