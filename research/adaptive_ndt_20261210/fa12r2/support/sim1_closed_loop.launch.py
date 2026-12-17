"""SIM-1 native fusion/NDT + the unchanged ESKF, isolated for FA12-R2."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode


def _nodes(context):
    eskf_params = LaunchConfiguration("eskf_params").perform(context)
    sim_aliases = [
        ("/flyeagle/lidar_front/points", "/sensor/lidar_front/points"),
        ("/flyeagle/lidar_left/points", "/sensor/lidar_left/points"),
        ("/flyeagle/lidar_right/points", "/sensor/lidar_right/points"),
        ("/flyeagle/vectornav/raw/common", "/vectornav/raw/common"),
    ]
    return [
        Node(package="a2rl_ahrs", executable="ahrs_node", name="a2rl_ahrs",
             parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="lidar_fusion_undistorition",
             executable="lidar_fusion_undistorition_node",
             name="lidar_fusion_undis_node",
             parameters=[{"use_sim_time": True}], remappings=sim_aliases,
             output="screen"),
        ComposableNodeContainer(
            name="lidar_ndt_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", output="screen",
            composable_node_descriptions=[ComposableNode(
                package="lidar_ndt", plugin="NDTComponent", name="lidar_ndt",
                parameters=[{"use_sim_time": True}],
                extra_arguments=[{"use_intra_process_comms": True}])]),
        Node(package="eskf_localizer", executable="eskf_node", name="eskf_localizer",
             parameters=[eskf_params, {"use_sim_time": True}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("eskf_params"),
        OpaqueFunction(function=_nodes),
    ])
