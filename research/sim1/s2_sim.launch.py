"""SIM-1 S2: staged original C++ fusion, G0 CUDA-NDT, external 15D ESKF.

Recorded /tf_static and /clock come only from the bag. No global_init,
robot_state_publisher, real-car Deskew, or continuous GT input is launched.
"""
from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

ROOT = Path(__file__).resolve().parent


def stack(context):
    config = str(ROOT)
    log_dir = LaunchConfiguration("ndt_log_dir").perform(context)
    return [
        Node(package="lidar_fusion_undistorition", executable="lidar_fusion_undistorition_node",
             name="lidar_fusion_undis_node", parameters=[{"use_sim_time": True}], output="screen"),
        Node(package="eskf_localizer", executable="eskf_node", name="eskf_localizer",
             parameters=[f"{config}/eskf_sim.yaml", {"use_sim_time": True}], output="screen"),
        ComposableNodeContainer(
            name="sim1_lidar_container", namespace="", package="rclcpp_components",
            executable="component_container_mt", output="screen",
            composable_node_descriptions=[ComposableNode(
                package="lidar_ndt", plugin="NDTComponent", name="lidar_ndt",
                parameters=[{"config_file": f"{config}/ndt_sim.yaml", "log_dir": log_dir,
                    "use_sim_time": True, "publish_atomic_match": True,
                    "atomic_match_topic": "/localization/lidar_match"}],
                extra_arguments=[{"use_intra_process_comms": True}])]),
        Node(package="base_observer", executable="base_observer_node", name="base_observer_node",
             parameters=[{"use_ekf": True, "use_ins": False, "use_sim": False,
                 "use_eskf_posterior_velocity": True, "use_sim_time": True}], output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("ndt_log_dir", default_value="/tmp/sim1_ndt"),
        OpaqueFunction(function=stack),
    ])
