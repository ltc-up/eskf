"""FA12 research launch: native Map-A/Map-B NDT and the unchanged 15D ESKF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def _nodes(context):
    params = LaunchConfiguration("eskf_params").perform(context)
    return [
        Node(package="a2rl_ahrs", executable="ahrs_node", name="a2rl_ahrs",
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="eskf_localizer", executable="eskf_node", name="eskf_localizer",
             parameters=[params, {"use_sim_time": True}], output="screen"),
        ComposableNodeContainer(
            name="lidar_ndt_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", output="screen",
            composable_node_descriptions=[
                ComposableNode(package="lidar_ndt_v1", plugin="NDTComponent", name="ndt_node",
                               extra_arguments=[{"use_intra_process_comms": True}]),
                ComposableNode(package="lidar_fusion_undistorition_v1",
                               plugin="LidarFuisonUndistoritionComponent", name="lidar_node",
                               extra_arguments=[{"use_intra_process_comms": True}]),
            ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("eskf_params"),
        OpaqueFunction(function=_nodes),
    ])
